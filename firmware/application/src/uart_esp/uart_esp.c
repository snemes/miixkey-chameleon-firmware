#include "uart_esp.h"
#include "syssleep.h"

#include "dataframe.h"
#include "netdata.h"
#include "app_error.h"
#include "app_util_platform.h"
#include "nrf.h"
#include "nrf_gpio.h"
#include "nrf_drv_uart.h"
#include "nrf_timer.h"
#include "nrf_uarte.h"
#include "nrfx_ppi.h"
#include "nrfx_timer.h"
#include <string.h>

#define UART_ESP_TX_PIN NRF_GPIO_PIN_MAP(0, 6)
#define UART_ESP_RX_PIN NRF_GPIO_PIN_MAP(0, 8)
#define UART_ESP_BAUDRATE NRF_UART_BAUDRATE_115200
#define UART_ESP_DMA_BUF_SIZE 256U
#define UART_ESP_DMA_BUF_COUNT 2U
#define UART_ESP_RX_IDLE_TIMEOUT_US 500U
#define UART_ESP_RXSTARTED_SPIN_LIMIT 8192U
#define UART_ESP_RX_RING_SIZE 8192U
#define UART_ESP_RX_RING_MASK (UART_ESP_RX_RING_SIZE - 1U)

static nrf_drv_uart_t m_uart = NRF_DRV_UART_INSTANCE(1);
static const nrfx_timer_t m_rx_idle_timer = NRFX_TIMER_INSTANCE(3);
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
static nrf_ppi_channel_t m_ppi_rxdrdy_count = (nrf_ppi_channel_t)PPI_CH_NUM;
static nrf_ppi_channel_t m_ppi_endrx_capt = (nrf_ppi_channel_t)PPI_CH_NUM;
static nrf_ppi_channel_t m_ppi_rxdrdy_idle = (nrf_ppi_channel_t)PPI_CH_NUM;
static nrf_ppi_channel_t m_ppi_idle_capt = (nrf_ppi_channel_t)PPI_CH_NUM;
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

static void uart_esp_wait_rxstarted(void) {
    for (uint32_t spin = 0U; spin < UART_ESP_RXSTARTED_SPIN_LIMIT; spin++) {
        if (nrf_uarte_event_check(NRF_UARTE1, NRF_UARTE_EVENT_RXSTARTED)) {
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXSTARTED);
            return;
        }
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
    nrfx_timer_pause(&m_rx_idle_timer);
    nrfx_timer_clear(&m_rx_idle_timer);
    nrf_timer_event_clear(NRF_TIMER3, NRF_TIMER_EVENT_COMPARE0);

    NRF_TIMER1->TASKS_CLEAR = 1U;
    m_cur_rx_slot = 0U;
    m_sub_rx_count = 0U;
    m_total_rx_count = 0U;
    m_rx_rearm_mask = 0U;

    /* Per nRF52840 PS §6.34.3, RXD.PTR is double-buffered and must not be
     * updated with the secondary slot until EVENTS_RXSTARTED confirms that
     * TASKS_STARTRX has latched slot 0. */
    nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXSTARTED);
    uart_esp_arm_slot_locked(0U);
    if (m_rx_rearm_mask == 0U) {
        uart_esp_wait_rxstarted();
        uart_esp_arm_slot_locked(1U);
    }
}

static void uart_esp_drain_partial_dma_locked(uint32_t captured_count) {
    if (m_rx_restart_needed || nrf_uarte_event_check(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX)) {
        return;
    }

    int32_t unread_signed = (int32_t)(captured_count - m_total_rx_count);
    if (unread_signed <= 0) {
        return;
    }

    uint32_t unread = (uint32_t)unread_signed;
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
}

static void uart_esp_maintenance_locked(void) {
    if (m_rx_restart_needed) {
        if (nrf_uarte_event_check(NRF_UARTE1, NRF_UARTE_EVENT_RXTO)) {
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXTO);
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX);
            nrf_uarte_int_enable(NRF_UARTE1, NRF_UARTE_INT_RXTO_MASK);
            m_rx_restart_needed = false;
            uart_esp_start_double_buffered_rx_locked();
        } else {
            nrfx_timer_clear(&m_rx_idle_timer);
            nrfx_timer_resume(&m_rx_idle_timer);
        }
        return;
    }

    if (m_rx_rearm_mask != 0U) {
        for (uint8_t slot = 0U; slot < UART_ESP_DMA_BUF_COUNT; slot++) {
            if ((m_rx_rearm_mask & (1U << slot)) != 0U) {
                uart_esp_arm_slot_locked(slot);
            }
        }
    }
}

static void uart_esp_idle_timer_handler(nrf_timer_event_t event_type, void *p_context) {
    (void)p_context;
    if (event_type != NRF_TIMER_EVENT_COMPARE0 || !m_initialized) {
        return;
    }

    CRITICAL_REGION_ENTER();
    if (m_rx_restart_needed) {
        uart_esp_maintenance_locked();
    } else {
        uart_esp_drain_partial_dma_locked(NRF_TIMER1->CC[1]);
    }
    CRITICAL_REGION_EXIT();
}

static void uart_esp_ppi_free_channel(nrf_ppi_channel_t *channel) {
    if (*channel != (nrf_ppi_channel_t)PPI_CH_NUM) {
        (void)nrfx_ppi_channel_disable(*channel);
        (void)nrfx_ppi_channel_free(*channel);
        *channel = (nrf_ppi_channel_t)PPI_CH_NUM;
    }
}

static void uart_esp_timers_ppi_init(void) {
    NRF_TIMER1->TASKS_STOP = 1U;
    NRF_TIMER1->MODE = TIMER_MODE_MODE_Counter;
    NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    NRF_TIMER1->TASKS_CLEAR = 1U;
    NRF_TIMER1->TASKS_START = 1U;

    nrfx_timer_config_t timer_cfg = NRFX_TIMER_DEFAULT_CONFIG;
    timer_cfg.frequency = NRF_TIMER_FREQ_1MHz;
    timer_cfg.mode = NRF_TIMER_MODE_TIMER;
    timer_cfg.bit_width = NRF_TIMER_BIT_WIDTH_32;
    timer_cfg.interrupt_priority = APP_IRQ_PRIORITY_LOW;
    APP_ERROR_CHECK(nrfx_timer_init(&m_rx_idle_timer, &timer_cfg,
                                    uart_esp_idle_timer_handler));
    nrfx_timer_extended_compare(
        &m_rx_idle_timer,
        NRF_TIMER_CC_CHANNEL0,
        UART_ESP_RX_IDLE_TIMEOUT_US,
        NRF_TIMER_SHORT_COMPARE0_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE0_STOP_MASK,
        true);

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_rxdrdy_count));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_rxdrdy_count,
        nrf_uarte_event_address_get(NRF_UARTE1, NRF_UARTE_EVENT_RXDRDY),
        (uint32_t)&NRF_TIMER1->TASKS_COUNT));

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_endrx_capt));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_endrx_capt,
        nrf_uarte_event_address_get(NRF_UARTE1, NRF_UARTE_EVENT_ENDRX),
        (uint32_t)&NRF_TIMER1->TASKS_CAPTURE[0]));

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_rxdrdy_idle));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_rxdrdy_idle,
        nrf_uarte_event_address_get(NRF_UARTE1, NRF_UARTE_EVENT_RXDRDY),
        nrfx_timer_task_address_get(&m_rx_idle_timer, NRF_TIMER_TASK_START)));
    APP_ERROR_CHECK(nrfx_ppi_channel_fork_assign(
        m_ppi_rxdrdy_idle,
        nrfx_timer_task_address_get(&m_rx_idle_timer, NRF_TIMER_TASK_CLEAR)));

    APP_ERROR_CHECK(nrfx_ppi_channel_alloc(&m_ppi_idle_capt));
    APP_ERROR_CHECK(nrfx_ppi_channel_assign(
        m_ppi_idle_capt,
        nrfx_timer_compare_event_address_get(&m_rx_idle_timer, NRF_TIMER_CC_CHANNEL0),
        (uint32_t)&NRF_TIMER1->TASKS_CAPTURE[1]));

    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_rxdrdy_count));
    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_endrx_capt));
    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_rxdrdy_idle));
    APP_ERROR_CHECK(nrfx_ppi_channel_enable(m_ppi_idle_capt));
}

static void uart_esp_timers_ppi_uninit(void) {
    uart_esp_ppi_free_channel(&m_ppi_rxdrdy_count);
    uart_esp_ppi_free_channel(&m_ppi_endrx_capt);
    uart_esp_ppi_free_channel(&m_ppi_rxdrdy_idle);
    uart_esp_ppi_free_channel(&m_ppi_idle_capt);

    nrfx_timer_uninit(&m_rx_idle_timer);

    NRF_TIMER1->TASKS_STOP = 1U;
    NRF_TIMER1->TASKS_CLEAR = 1U;
}

void uart_esp_sleep_after_tx(void) {
    m_sleep_after_tx = true;
    sleep_timer_stop();
}

static void uart_esp_process_rx(void) {
    if (m_sleep_after_tx) {
        if (m_tx_busy) return;
        m_sleep_after_tx = false;
        /* TX_DONE has occurred; let the main loop perform normal shutdown. */
        sleep_timer_start(1);
        return;
    }

    CRITICAL_REGION_ENTER();
    uart_esp_maintenance_locked();
    CRITICAL_REGION_EXIT();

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
        m_cur_rx_slot = (uint8_t)(completed_slot ^ 1U);
        if (m_rx_rearm_mask == 0U) {
            uart_esp_wait_rxstarted();
            uart_esp_arm_slot_locked(completed_slot);
        } else {
            nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXSTARTED);
            uart_esp_arm_slot_locked(m_cur_rx_slot);
            if (m_rx_rearm_mask == 0U) {
                uart_esp_wait_rxstarted();
                uart_esp_arm_slot_locked(completed_slot);
            }
        }
    } else if (event->type == NRF_DRV_UART_EVT_TX_DONE) {
        m_tx_busy = false;
    } else if (event->type == NRF_DRV_UART_EVT_ERROR) {
        /* Mask RXTO IRQ so nrfx_uarte's ISR cannot clear EVENTS_RXTO while
         * rx_buffer_length is 0, then kick m_rx_idle_timer to restart RX
         * deterministically once STOPRX finishes. */
        nrf_uarte_shorts_disable(NRF_UARTE1, NRF_UARTE_SHORT_ENDRX_STARTRX);
        nrf_uarte_int_disable(NRF_UARTE1, NRF_UARTE_INT_RXTO_MASK);
        nrf_uarte_event_clear(NRF_UARTE1, NRF_UARTE_EVENT_RXTO);
        nrf_uarte_task_trigger(NRF_UARTE1, NRF_UARTE_TASK_STOPRX);
        m_rx_restart_needed = true;
        nrfx_timer_clear(&m_rx_idle_timer);
        nrfx_timer_resume(&m_rx_idle_timer);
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
    config.interrupt_priority = APP_IRQ_PRIORITY_LOW_MID;

    APP_ERROR_CHECK(nrf_drv_uart_init(&m_uart, &config, uart_esp_evt_handler));
    /* Keep RX pulled high so ESP32 resets or high-Z states do not trigger break errors. */
    nrf_gpio_cfg_input(UART_ESP_RX_PIN, NRF_GPIO_PIN_PULLUP);
    uart_esp_timers_ppi_init();
    data_frame_register_source_pump(DATA_FRAME_SOURCE_UART, uart_esp_process_rx);

    CRITICAL_REGION_ENTER();
    m_rx_restart_needed = false;
    uart_esp_start_double_buffered_rx_locked();
    m_initialized = true;
    CRITICAL_REGION_EXIT();
    APP_ERROR_CHECK_BOOL(m_rx_rearm_mask == 0U);
}

void uart_esp_prepare_system_off(void) {
    if (m_initialized) {
        m_initialized = false;
        uart_esp_timers_ppi_uninit();
        nrf_drv_uart_uninit(&m_uart);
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
