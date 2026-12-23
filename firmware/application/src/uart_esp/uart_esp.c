#include "uart_esp.h"
#include "syssleep.h"

#include "dataframe.h"
#include "netdata.h"
#include "app_error.h"
#include "app_timer.h"
#include "app_util_platform.h"
#include "nrf.h"
#include "nrf_gpio.h"
#include "nrf_drv_uart.h"
#include "nrf_uarte.h"
#include "nrfx_ppi.h"
#include <string.h>

#define UART_ESP_TX_PIN NRF_GPIO_PIN_MAP(0, 6)
#define UART_ESP_RX_PIN NRF_GPIO_PIN_MAP(0, 8)
#define UART_ESP_BAUDRATE NRF_UART_BAUDRATE_115200
#define UART_ESP_DMA_BUF_SIZE 256U
#define UART_ESP_DMA_BUF_COUNT 2U
#define UART_ESP_RX_IDLE_TICKS 2U
#define UART_ESP_RX_RING_SIZE 8192U
#define UART_ESP_RX_RING_MASK (UART_ESP_RX_RING_SIZE - 1U)

static nrf_drv_uart_t m_uart = NRF_DRV_UART_INSTANCE(1);
static uint8_t m_rx_dma_buf[UART_ESP_DMA_BUF_COUNT][UART_ESP_DMA_BUF_SIZE];
static uint8_t m_rx_ring[UART_ESP_RX_RING_SIZE];
static uint8_t m_tx_buffer[sizeof(netdata_frame_raw_t)];
static volatile uint16_t m_rx_head;
static volatile uint16_t m_rx_tail;
static volatile bool m_rx_ring_overflow;
static volatile bool m_rx_restart_needed;
static volatile uint8_t m_rx_rearm_mask;
static uint8_t m_cur_rx_slot;
static uint16_t m_sub_rx_count;
static uint32_t m_total_rx_count;
static uint32_t m_poll_seen_count;
static uint32_t m_poll_seen_tick;
static bool m_poll_pending;
static nrf_ppi_channel_t m_ppi_rxdrdy = (nrf_ppi_channel_t)PPI_CH_NUM;
static nrf_ppi_channel_t m_ppi_endrx = (nrf_ppi_channel_t)PPI_CH_NUM;
static volatile bool m_initialized;
static volatile bool m_tx_busy;
static bool m_sleep_after_tx;
static volatile bool m_wakeup_from_system_off;

static void uart_esp_rx_enqueue_slice_locked(const uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; i++) {
        uint16_t next = (uint16_t)((m_rx_head + 1U) & UART_ESP_RX_RING_MASK);
        if (next == m_rx_tail) {
            m_rx_ring_overflow = true;
            return;
        }
        m_rx_ring[m_rx_head] = data[i];
        m_rx_head = next;
    }
}

static void uart_esp_arm_slot_locked(uint8_t slot) {
    ret_code_t result = nrfx_uarte_rx(&m_uart.uarte, m_rx_dma_buf[slot], UART_ESP_DMA_BUF_SIZE);
    if (result == NRF_SUCCESS) {
        m_rx_rearm_mask &= (uint8_t)~(1U << slot);
    } else {
        m_rx_rearm_mask |= (uint8_t)(1U << slot);
    }
}

static void uart_esp_start_double_buffered_rx_locked(void) {
    NRF_TIMER1->TASKS_CLEAR = 1U;
    m_cur_rx_slot = 0U;
    m_sub_rx_count = 0U;
    m_total_rx_count = 0U;
    m_poll_seen_count = 0U;
    m_poll_seen_tick = 0U;
    m_poll_pending = false;
    m_rx_rearm_mask = 0U;

    uart_esp_arm_slot_locked(0U);
    uart_esp_arm_slot_locked(1U);
}

static void uart_esp_ppi_init(void) {
    NRF_TIMER1->TASKS_STOP = 1U;
    NRF_TIMER1->MODE = TIMER_MODE_MODE_Counter;
    NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    NRF_TIMER1->TASKS_CLEAR = 1U;
    NRF_TIMER1->TASKS_START = 1U;

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_rxdrdy));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_rxdrdy,
        nrf_uarte_event_address_get(NRF_UARTE1, NRF_UARTE_EVENT_RXDRDY),
        (uint32_t)&NRF_TIMER1->TASKS_COUNT));
    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_rxdrdy));

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_endrx));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_endrx,
        nrf_uarte_event_address_get(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX),
        (uint32_t)&NRF_TIMER1->TASKS_CAPTURE[0]));
    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_endrx));
}

static void uart_esp_ppi_uninit(void) {
    if (m_ppi_rxdrdy != (nrf_ppi_channel_t)PPI_CH_NUM) {
        (void)nrfx_ppi_channel_disable(m_ppi_rxdrdy);
        (void)nrfx_ppi_channel_free(m_ppi_rxdrdy);
        m_ppi_rxdrdy = (nrf_ppi_channel_t)PPI_CH_NUM;
    }
    if (m_ppi_endrx != (nrf_ppi_channel_t)PPI_CH_NUM) {
        (void)nrfx_ppi_channel_disable(m_ppi_endrx);
        (void)nrfx_ppi_channel_free(m_ppi_endrx);
        m_ppi_endrx = (nrf_ppi_channel_t)PPI_CH_NUM;
    }
    NRF_TIMER1->TASKS_STOP = 1U;
    NRF_TIMER1->TASKS_CLEAR = 1U;
}

void uart_esp_sleep_after_tx(void) {
    m_sleep_after_tx = true;
    sleep_timer_stop();
}

static void uart_esp_poll_partial_dma(void) {
    CRITICAL_REGION_ENTER();
    if (m_rx_restart_needed) {
        if (nrf_uarte_event_check(NRF_UARTE1, NRF_UARTE_EVENT_RXTO)) {
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXTO);
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX);
            m_rx_restart_needed = false;
            uart_esp_start_double_buffered_rx_locked();
        }
    } else {
        if (m_rx_rearm_mask != 0U) {
            for (uint8_t slot = 0U; slot < UART_ESP_DMA_BUF_COUNT; slot++) {
                if ((m_rx_rearm_mask & (1U << slot)) != 0U) {
                    uart_esp_arm_slot_locked(slot);
                }
            }
        }

        /* Let UARTE1_IRQHandler drain full DMA buffers first if ENDRX is pending. */
        if (!nrf_uarte_event_check(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX)) {
            NRF_TIMER1->TASKS_CAPTURE[1] = 1U;
            uint32_t current_count = NRF_TIMER1->CC[1];
            uint32_t unread = current_count - m_total_rx_count;
            if (unread == 0U) {
                m_poll_pending = false;
            } else if (!m_poll_pending || current_count != m_poll_seen_count) {
                m_poll_seen_count = current_count;
                m_poll_seen_tick = app_timer_cnt_get();
                m_poll_pending = true;
            } else if (app_timer_cnt_diff_compute(app_timer_cnt_get(),
                                                  m_poll_seen_tick) >= UART_ESP_RX_IDLE_TICKS) {
                uint32_t room = UART_ESP_DMA_BUF_SIZE - m_sub_rx_count;
                if (unread > room) {
                    unread = room;
                }
                if (unread > 0U) {
                    uart_esp_rx_enqueue_slice_locked(
                        &m_rx_dma_buf[m_cur_rx_slot][m_sub_rx_count], unread);
                    m_sub_rx_count = (uint16_t)(m_sub_rx_count + unread);
                    m_total_rx_count += unread;
                }
                m_poll_pending = false;
            }
        }
    }
    CRITICAL_REGION_EXIT();
}

static void uart_esp_process_rx(void) {
    if (m_sleep_after_tx) {
        if (m_tx_busy) return;
        m_sleep_after_tx = false;
        /* TX_DONE has occurred; let the main loop perform normal shutdown. */
        sleep_timer_start(1);
        return;
    }

    uart_esp_poll_partial_dma();

    if (m_rx_ring_overflow) {
        m_rx_ring_overflow = false;
        data_frame_reset_source(DATA_FRAME_SOURCE_UART);
    }

    /* Keep command processing half-duplex so every parsed request has a TX
     * buffer available for its response. Bytes can continue accumulating in
     * the hardware-independent ring while EasyDMA is transmitting. */
    if (m_tx_busy) {
        return;
    }

    while (m_rx_tail != m_rx_head &&
           !data_frame_source_ready(DATA_FRAME_SOURCE_UART)) {
        uint8_t byte = m_rx_ring[m_rx_tail];
        m_rx_tail = (uint16_t)((m_rx_tail + 1U) & UART_ESP_RX_RING_MASK);
        data_frame_receive_from(DATA_FRAME_SOURCE_UART, &byte, 1);
    }
}

static void uart_esp_evt_handler(nrf_drv_uart_event_t *event, void *context) {
    (void)context;
    if (event->type == NRF_DRV_UART_EVT_RX_DONE) {
        uint8_t completed_slot =
            (event->data.rxtx.p_data == m_rx_dma_buf[1]) ? 1U : 0U;
        if (event->data.rxtx.bytes > m_sub_rx_count) {
            uart_esp_rx_enqueue_slice_locked(
                &event->data.rxtx.p_data[m_sub_rx_count],
                event->data.rxtx.bytes - m_sub_rx_count);
        }
        m_total_rx_count = NRF_TIMER1->CC[0];
        m_sub_rx_count = 0U;
        m_poll_pending = false;
        m_cur_rx_slot = (uint8_t)(completed_slot ^ 1U);
        uart_esp_arm_slot_locked(completed_slot);
    } else if (event->type == NRF_DRV_UART_EVT_TX_DONE) {
        m_tx_busy = false;
    } else if (event->type == NRF_DRV_UART_EVT_ERROR) {
        /* Stop the faulted DMA transfer cleanly without discarding valid frames
         * already queued in m_rx_ring; dataframe LRC checks resync framing. */
        nrf_uarte_shorts_disable(NRF_UARTE1, NRF_UARTE_SHORT_ENDRX_STARTRX);
        nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXTO);
        nrf_uarte_task_trigger(NRF_UARTE1, NRF_UARTE_TASK_STOPRX);
        m_rx_restart_needed = true;
    }
}

void uart_esp_init(void) {
    /* The wake latch is only valid until the RX pin is reconfigured by UARTE. */
    m_wakeup_from_system_off = nrf_gpio_pin_latch_get(UART_ESP_RX_PIN) != 0;
    nrf_gpio_pin_latch_clear(UART_ESP_RX_PIN);

    nrf_drv_uart_config_t config = NRF_DRV_UART_DEFAULT_CONFIG;
    config.pseltxd = UART_ESP_TX_PIN;
    config.pselrxd = UART_ESP_RX_PIN;
    config.pselrts = NRF_UART_PSEL_DISCONNECTED;
    config.pselcts = NRF_UART_PSEL_DISCONNECTED;
    config.hwfc = NRF_UART_HWFC_DISABLED;
    config.baudrate = UART_ESP_BAUDRATE;

    APP_ERROR_CHECK(nrf_drv_uart_init(&m_uart, &config, uart_esp_evt_handler));
    uart_esp_ppi_init();

    CRITICAL_REGION_ENTER();
    m_rx_restart_needed = false;
    uart_esp_start_double_buffered_rx_locked();
    CRITICAL_REGION_EXIT();
    APP_ERROR_CHECK_BOOL(m_rx_rearm_mask == 0U);

    data_frame_register_source_pump(DATA_FRAME_SOURCE_UART, uart_esp_process_rx);
    m_initialized = true;
}

void uart_esp_prepare_system_off(void) {
    if (m_initialized) {
        uart_esp_ppi_uninit();
        nrf_drv_uart_uninit(&m_uart);
        m_initialized = false;
    }
    m_rx_restart_needed = false;
    m_rx_rearm_mask = 0U;
    m_tx_busy = false;

    /* UART idles high; the first low start bit wakes the nRF52840. */
    nrf_gpio_cfg_sense_input(UART_ESP_RX_PIN, NRF_GPIO_PIN_PULLUP,
                             NRF_GPIO_PIN_SENSE_LOW);
}

bool uart_esp_was_wakeup(void) {
    bool was_wakeup = m_wakeup_from_system_off;
    m_wakeup_from_system_off = false;
    return was_wakeup;
}

bool uart_esp_is_working(void) {
    return m_initialized;
}

bool uart_esp_can_write(void) {
    return m_initialized && !m_tx_busy;
}

uart_esp_write_result_t uart_esp_write(const void *data, uint16_t length) {
    if (!m_initialized || data == NULL || length == 0 || length > sizeof(m_tx_buffer)) {
        return UART_ESP_WRITE_INVALID_ARGUMENT;
    }
    bool already_busy = false;
    CRITICAL_REGION_ENTER();
    if (m_tx_busy) {
        already_busy = true;
    } else {
        m_tx_busy = true;
    }
    CRITICAL_REGION_EXIT();
    if (already_busy) {
        return UART_ESP_WRITE_BUSY;
    }

    memcpy(m_tx_buffer, data, length);
    ret_code_t ret = nrfx_uarte_tx(&m_uart.uarte, m_tx_buffer, length);
    if (ret != NRF_SUCCESS) {
        m_tx_busy = false;
        return ret == NRF_ERROR_BUSY ? UART_ESP_WRITE_BUSY : UART_ESP_WRITE_ERROR;
    }
    return UART_ESP_WRITE_OK;
}
