#define NRF_LOG_MODULE_NAME ble_hid_keyboard

#include "ble_hid_keyboard.h"

#include <string.h>

#include "app_error.h"
#include "app_util_platform.h"
#include "ble_hids.h"
#include "ble_srv_common.h"
#include "nrf_error.h"
#include "nrf_log.h"
#include "nrf_sdh_ble.h"
#include "peer_manager.h"

NRF_LOG_MODULE_REGISTER();

#define HID_INPUT_REPORT_INDEX  0u
#define HID_OUTPUT_REPORT_INDEX 0u
#define HID_REPORT_QUEUE_SIZE   8u
#define HID_PROTOCOL_MODE_BOOT   0u
#define HID_PROTOCOL_MODE_REPORT 1u

BLE_HIDS_DEF(m_hids, NRF_SDH_BLE_TOTAL_LINK_COUNT,
             BLE_HID_KEYBOARD_REPORT_SIZE, 1u);

static const uint8_t m_report_map[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x06,       /* Usage (Keyboard) */
    0xA1, 0x01,       /* Collection (Application) */
    0x05, 0x07,       /* Usage Page (Keyboard/Keypad) */
    0x19, 0xE0,       /* Usage Minimum (Keyboard Left Control) */
    0x29, 0xE7,       /* Usage Maximum (Keyboard Right GUI) */
    0x15, 0x00,       /* Logical Minimum (0) */
    0x25, 0x01,       /* Logical Maximum (1) */
    0x75, 0x01,       /* Report Size (1) */
    0x95, 0x08,       /* Report Count (8) */
    0x81, 0x02,       /* Input (Data, Variable, Absolute) */
    0x95, 0x01,       /* Report Count (1) */
    0x75, 0x08,       /* Report Size (8) */
    0x81, 0x01,       /* Input (Constant) */
    0x95, 0x06,       /* Report Count (6) */
    0x75, 0x08,       /* Report Size (8) */
    0x15, 0x00,       /* Logical Minimum (0) */
    0x25, 0x65,       /* Logical Maximum (101) */
    0x05, 0x07,       /* Usage Page (Keyboard/Keypad) */
    0x19, 0x00,       /* Usage Minimum (Reserved) */
    0x29, 0x65,       /* Usage Maximum (Keyboard Application) */
    0x81, 0x00,       /* Input (Data, Array, Absolute) */
    0x95, 0x05,       /* Report Count (5) */
    0x75, 0x01,       /* Report Size (1) */
    0x05, 0x08,       /* Usage Page (LEDs) */
    0x19, 0x01,       /* Usage Minimum (Num Lock) */
    0x29, 0x05,       /* Usage Maximum (Kana) */
    0x91, 0x02,       /* Output (Data, Variable, Absolute) */
    0x95, 0x01,       /* Report Count (1) */
    0x75, 0x03,       /* Report Size (3) */
    0x91, 0x01,       /* Output (Constant) */
    0xC0,             /* End Collection */
};

/* ble_hids_init() retains these pointers for later BLE events. */
static ble_hids_inp_rep_init_t m_input_report;
static ble_hids_outp_rep_init_t m_output_report;
static uint8_t m_report_queue[HID_REPORT_QUEUE_SIZE][BLE_HID_KEYBOARD_REPORT_SIZE];
static uint8_t m_queue_head;
static uint8_t m_queue_tail;
static uint8_t m_queue_count;
static uint32_t m_queue_generation;
static bool m_flushing;
static bool m_flush_pending;
static uint16_t m_conn_handle = BLE_CONN_HANDLE_INVALID;
static bool m_enabled;
static bool m_pairing_allowed;
static bool m_encrypted;
static bool m_report_notifications_enabled;
static bool m_boot_notifications_enabled;
static bool m_suspended;
static bool m_initialized;
static uint8_t m_protocol_mode = HID_PROTOCOL_MODE_REPORT;
static uint8_t m_led_state;

static void queue_clear_locked(void) {
    m_queue_head = 0u;
    m_queue_tail = 0u;
    m_queue_count = 0u;
    m_queue_generation++;
}

static bool queue_push_locked(const uint8_t report[BLE_HID_KEYBOARD_REPORT_SIZE]) {
    if (m_queue_count >= HID_REPORT_QUEUE_SIZE) {
        return false;
    }
    memcpy(m_report_queue[m_queue_tail], report, BLE_HID_KEYBOARD_REPORT_SIZE);
    m_queue_tail = (uint8_t)((m_queue_tail + 1u) % HID_REPORT_QUEUE_SIZE);
    m_queue_count++;
    return true;
}

static void queue_pop_locked(void) {
    if (m_queue_count == 0u) {
        return;
    }
    m_queue_head = (uint8_t)((m_queue_head + 1u) % HID_REPORT_QUEUE_SIZE);
    m_queue_count--;
}

static bool notifications_ready_locked(void) {
    return m_protocol_mode == HID_PROTOCOL_MODE_BOOT
               ? m_boot_notifications_enabled
               : m_report_notifications_enabled;
}

static bool transport_ready_locked(void) {
    return m_conn_handle != BLE_CONN_HANDLE_INVALID && m_encrypted &&
           notifications_ready_locked() && !m_suspended;
}

static uint32_t send_one(uint8_t *report, uint16_t conn_handle, uint8_t protocol_mode) {
    if (protocol_mode == HID_PROTOCOL_MODE_BOOT) {
        return ble_hids_boot_kb_inp_rep_send(&m_hids,
                                             BLE_HID_KEYBOARD_REPORT_SIZE,
                                             report, conn_handle);
    }
    return ble_hids_inp_rep_send(&m_hids, HID_INPUT_REPORT_INDEX,
                                 BLE_HID_KEYBOARD_REPORT_SIZE, report,
                                 conn_handle);
}

static ble_hid_keyboard_result_t flush_queue(void) {
    bool ready = false;
    bool already_flushing = false;
    CRITICAL_REGION_ENTER();
    ready = transport_ready_locked();
    if (ready) {
        if (m_flushing) {
            m_flush_pending = true;
            already_flushing = true;
        } else {
            m_flushing = true;
        }
    }
    CRITICAL_REGION_EXIT();

    if (!ready) {
        return BLE_HID_KEYBOARD_INVALID_STATE;
    }
    if (already_flushing) {
        return BLE_HID_KEYBOARD_OK;
    }

    while (true) {
        uint8_t report[BLE_HID_KEYBOARD_REPORT_SIZE];
        uint16_t conn_handle = BLE_CONN_HANDLE_INVALID;
        uint8_t protocol_mode = HID_PROTOCOL_MODE_REPORT;
        uint32_t generation = 0u;
        bool has_item = false;

        CRITICAL_REGION_ENTER();
        m_flush_pending = false;
        ready = transport_ready_locked();
        if (!ready || m_queue_count == 0u) {
            m_flushing = false;
        } else {
            has_item = true;
            memcpy(report, m_report_queue[m_queue_head], sizeof(report));
            conn_handle = m_conn_handle;
            protocol_mode = m_protocol_mode;
            generation = m_queue_generation;
        }
        CRITICAL_REGION_EXIT();

        if (!ready) {
            return BLE_HID_KEYBOARD_INVALID_STATE;
        }
        if (!has_item) {
            return BLE_HID_KEYBOARD_OK;
        }

        /* SoftDevice SVCs must be invoked outside CRITICAL_REGION_ENTER(). */
        uint32_t err = send_one(report, conn_handle, protocol_mode);

        bool retry_loop = false;
        CRITICAL_REGION_ENTER();
        if (err == NRF_SUCCESS) {
            if (generation == m_queue_generation) {
                queue_pop_locked();
            }
            retry_loop = true;
        } else if ((err == NRF_ERROR_RESOURCES || err == NRF_ERROR_BUSY) && m_flush_pending) {
            retry_loop = true;
        } else {
            m_flushing = false;
            m_flush_pending = false;
        }
        CRITICAL_REGION_EXIT();

        if (retry_loop) {
            continue;
        }
        if (err == NRF_ERROR_RESOURCES || err == NRF_ERROR_BUSY) {
            return BLE_HID_KEYBOARD_OK;
        }
        if (err == NRF_ERROR_INVALID_STATE || err == NRF_ERROR_NOT_FOUND) {
            return BLE_HID_KEYBOARD_INVALID_STATE;
        }
        NRF_LOG_ERROR("HID report send failed: 0x%08x", err);
        return BLE_HID_KEYBOARD_INTERNAL_ERROR;
    }
}

static void hids_error_handler(uint32_t error) {
    NRF_LOG_ERROR("HIDS error: 0x%08x", error);
}

static void hids_evt_handler(ble_hids_t *hids, ble_hids_evt_t *event) {
    (void)hids;
    switch (event->evt_type) {
        case BLE_HIDS_EVT_NOTIF_ENABLED:
            CRITICAL_REGION_ENTER();
            if (event->params.notification.char_id.uuid == BLE_UUID_REPORT_CHAR &&
                    event->params.notification.char_id.rep_type == BLE_HIDS_REP_TYPE_INPUT &&
                    event->params.notification.char_id.rep_index == HID_INPUT_REPORT_INDEX) {
                m_report_notifications_enabled = true;
            } else if (event->params.notification.char_id.uuid ==
                       BLE_UUID_BOOT_KEYBOARD_INPUT_REPORT_CHAR) {
                m_boot_notifications_enabled = true;
            }
            CRITICAL_REGION_EXIT();
            (void)flush_queue();
            break;
        case BLE_HIDS_EVT_NOTIF_DISABLED:
            CRITICAL_REGION_ENTER();
            if (event->params.notification.char_id.uuid == BLE_UUID_REPORT_CHAR &&
                    event->params.notification.char_id.rep_type == BLE_HIDS_REP_TYPE_INPUT &&
                    event->params.notification.char_id.rep_index == HID_INPUT_REPORT_INDEX) {
                m_report_notifications_enabled = false;
            } else if (event->params.notification.char_id.uuid ==
                       BLE_UUID_BOOT_KEYBOARD_INPUT_REPORT_CHAR) {
                m_boot_notifications_enabled = false;
            }
            CRITICAL_REGION_EXIT();
            break;
        case BLE_HIDS_EVT_HOST_SUSP:
            CRITICAL_REGION_ENTER();
            m_suspended = true;
            CRITICAL_REGION_EXIT();
            break;
        case BLE_HIDS_EVT_HOST_EXIT_SUSP:
            CRITICAL_REGION_ENTER();
            m_suspended = false;
            CRITICAL_REGION_EXIT();
            (void)flush_queue();
            break;
        case BLE_HIDS_EVT_BOOT_MODE_ENTERED:
            CRITICAL_REGION_ENTER();
            m_protocol_mode = HID_PROTOCOL_MODE_BOOT;
            CRITICAL_REGION_EXIT();
            (void)flush_queue();
            break;
        case BLE_HIDS_EVT_REPORT_MODE_ENTERED:
            CRITICAL_REGION_ENTER();
            m_protocol_mode = HID_PROTOCOL_MODE_REPORT;
            CRITICAL_REGION_EXIT();
            (void)flush_queue();
            break;
        case BLE_HIDS_EVT_REP_CHAR_WRITE:
            if (event->params.char_write.char_id.rep_type == BLE_HIDS_REP_TYPE_OUTPUT &&
                event->params.char_write.char_id.rep_index == HID_OUTPUT_REPORT_INDEX &&
                event->params.char_write.len > 0u) {
                CRITICAL_REGION_ENTER();
                m_led_state = event->params.char_write.data[0];
                CRITICAL_REGION_EXIT();
            }
            break;
        default:
            break;
    }
}

void ble_hid_keyboard_init(void) {
    ble_hids_init_t init;

    memset(&init, 0, sizeof(init));
    memset(&m_input_report, 0, sizeof(m_input_report));
    memset(&m_output_report, 0, sizeof(m_output_report));

    m_input_report.max_len = BLE_HID_KEYBOARD_REPORT_SIZE;
    m_input_report.rep_ref.report_id = 0u;
    m_input_report.rep_ref.report_type = BLE_HIDS_REP_TYPE_INPUT;
    m_input_report.sec.rd = SEC_MITM;
    m_input_report.sec.wr = SEC_NO_ACCESS;
    m_input_report.sec.cccd_wr = SEC_MITM;

    m_output_report.max_len = 1u;
    m_output_report.rep_ref.report_id = 0u;
    m_output_report.rep_ref.report_type = BLE_HIDS_REP_TYPE_OUTPUT;
    m_output_report.sec.rd = SEC_MITM;
    m_output_report.sec.wr = SEC_MITM;
    m_output_report.sec.cccd_wr = SEC_NO_ACCESS;

    init.evt_handler = hids_evt_handler;
    init.error_handler = hids_error_handler;
    init.is_kb = true;
    init.is_mouse = false;
    init.inp_rep_count = 1u;
    init.p_inp_rep_array = &m_input_report;
    init.outp_rep_count = 1u;
    init.p_outp_rep_array = &m_output_report;
    init.rep_map.p_data = (uint8_t *)m_report_map;
    init.rep_map.data_len = sizeof(m_report_map);
    init.rep_map.rd_sec = SEC_MITM;
    init.hid_information.bcd_hid = 0x0111u;
    init.hid_information.b_country_code = 0u;
    init.hid_information.flags = HID_INFO_FLAG_NORMALLY_CONNECTABLE_MSK;
    init.hid_information.rd_sec = SEC_MITM;
    init.protocol_mode_rd_sec = SEC_MITM;
    init.protocol_mode_wr_sec = SEC_MITM;
    init.ctrl_point_wr_sec = SEC_MITM;
    init.boot_kb_inp_rep_sec.rd = SEC_MITM;
    init.boot_kb_inp_rep_sec.wr = SEC_NO_ACCESS;
    init.boot_kb_inp_rep_sec.cccd_wr = SEC_MITM;
    init.boot_kb_outp_rep_sec.rd = SEC_MITM;
    init.boot_kb_outp_rep_sec.wr = SEC_MITM;
    init.boot_kb_outp_rep_sec.cccd_wr = SEC_NO_ACCESS;

    uint32_t err = ble_hids_init(&m_hids, &init);
    if (err != NRF_SUCCESS) {
        NRF_LOG_ERROR("HIDS initialization failed: 0x%08x", err);
        m_initialized = false;
        return;
    }
    CRITICAL_REGION_ENTER();
    m_initialized = true;
    m_flushing = false;
    m_flush_pending = false;
    queue_clear_locked();
    CRITICAL_REGION_EXIT();
}

static bool cccd_notifications_enabled(uint16_t conn_handle, uint16_t handle) {
    uint8_t cccd[2];
    ble_gatts_value_t value = {.len = sizeof(cccd), .p_value = cccd};
    return sd_ble_gatts_value_get(conn_handle, handle, &value) == NRF_SUCCESS &&
           value.len == sizeof(cccd) && ble_srv_is_notification_enabled(cccd);
}

void ble_hid_keyboard_restore_notifications(uint16_t conn_handle) {
    if (!m_initialized || conn_handle == BLE_CONN_HANDLE_INVALID || conn_handle != m_conn_handle) {
        return;
    }
    bool report_enabled = cccd_notifications_enabled(conn_handle,
        m_hids.inp_rep_array[HID_INPUT_REPORT_INDEX].char_handles.cccd_handle);
    bool boot_enabled = cccd_notifications_enabled(conn_handle,
        m_hids.boot_kb_inp_rep_handles.cccd_handle);

    CRITICAL_REGION_ENTER();
    if (conn_handle == m_conn_handle) {
        m_report_notifications_enabled = report_enabled;
        m_boot_notifications_enabled = boot_enabled;
    }
    CRITICAL_REGION_EXIT();
    (void)flush_queue();
}

void ble_hid_keyboard_on_ble_evt(ble_evt_t const *event) {
    if (event == NULL) {
        return;
    }

    switch (event->header.evt_id) {
        case BLE_GAP_EVT_CONNECTED:
            CRITICAL_REGION_ENTER();
            m_conn_handle = event->evt.gap_evt.conn_handle;
            m_encrypted = false;
            m_report_notifications_enabled = false;
            m_boot_notifications_enabled = false;
            m_suspended = false;
            m_protocol_mode = HID_PROTOCOL_MODE_REPORT;
            queue_clear_locked();
            CRITICAL_REGION_EXIT();
            break;
        case BLE_GAP_EVT_DISCONNECTED:
            CRITICAL_REGION_ENTER();
            m_conn_handle = BLE_CONN_HANDLE_INVALID;
            m_encrypted = false;
            m_report_notifications_enabled = false;
            m_boot_notifications_enabled = false;
            m_suspended = false;
            queue_clear_locked();
            CRITICAL_REGION_EXIT();
            break;
        case BLE_GAP_EVT_CONN_SEC_UPDATE: {
            bool encrypted =
                event->evt.gap_evt.params.conn_sec_update.conn_sec.sec_mode.lv >= 2u;
            CRITICAL_REGION_ENTER();
            m_encrypted = encrypted;
            CRITICAL_REGION_EXIT();
            if (encrypted) {
                ble_hid_keyboard_restore_notifications(event->evt.gap_evt.conn_handle);
            }
            break;
        }
        case BLE_GATTS_EVT_HVN_TX_COMPLETE:
            (void)flush_queue();
            break;
        default:
            break;
    }
}

ble_hid_keyboard_result_t ble_hid_keyboard_configure(bool enabled,
                                                     bool pairing_allowed) {
    if (!m_initialized) {
        return BLE_HID_KEYBOARD_INTERNAL_ERROR;
    }
    if (pairing_allowed && !enabled) {
        return BLE_HID_KEYBOARD_INVALID_ARGUMENT;
    }

    bool send_release = false;
    CRITICAL_REGION_ENTER();
    if (!enabled && m_enabled) {
        uint8_t release[BLE_HID_KEYBOARD_REPORT_SIZE] = {0};
        queue_clear_locked();
        (void)queue_push_locked(release);
        send_release = true;
    }
    m_enabled = enabled;
    m_pairing_allowed = pairing_allowed;
    CRITICAL_REGION_EXIT();

    if (send_release) {
        (void)flush_queue();
    }

    if (!enabled) {
        CRITICAL_REGION_ENTER();
        if (m_queue_count == 0u) {
            queue_clear_locked();
        }
        CRITICAL_REGION_EXIT();
    }
    return BLE_HID_KEYBOARD_OK;
}

ble_hid_keyboard_result_t ble_hid_keyboard_send_report(
    const uint8_t report[BLE_HID_KEYBOARD_REPORT_SIZE]) {
    if (report == NULL) {
        return BLE_HID_KEYBOARD_INVALID_ARGUMENT;
    }
    if (!m_initialized) {
        return BLE_HID_KEYBOARD_INTERNAL_ERROR;
    }
    ble_hid_keyboard_result_t precheck = BLE_HID_KEYBOARD_OK;
    CRITICAL_REGION_ENTER();
    if (!m_enabled || !transport_ready_locked()) {
        precheck = BLE_HID_KEYBOARD_INVALID_STATE;
    } else if (!queue_push_locked(report)) {
        precheck = BLE_HID_KEYBOARD_BUSY;
    }
    CRITICAL_REGION_EXIT();
    if (precheck != BLE_HID_KEYBOARD_OK) {
        return precheck;
    }
    return flush_queue();
}

ble_hid_keyboard_result_t ble_hid_keyboard_release_all(void) {
    if (!m_initialized) {
        return BLE_HID_KEYBOARD_INTERNAL_ERROR;
    }
    uint8_t release[BLE_HID_KEYBOARD_REPORT_SIZE] = {0};
    bool pushed = false;
    CRITICAL_REGION_ENTER();
    queue_clear_locked();
    pushed = queue_push_locked(release);
    CRITICAL_REGION_EXIT();
    if (!pushed) {
        return BLE_HID_KEYBOARD_BUSY;
    }
    return flush_queue();
}

void ble_hid_keyboard_get_status(
    uint8_t status[BLE_HID_KEYBOARD_STATUS_SIZE]) {
    if (status == NULL) {
        return;
    }

    uint16_t conn_handle;
    uint8_t enabled;
    uint8_t pairing_allowed;
    uint8_t encrypted;
    uint8_t notif_ready;
    uint8_t suspended;
    uint8_t protocol_mode;
    uint8_t led_state;
    uint8_t queue_count;

    CRITICAL_REGION_ENTER();
    conn_handle = m_conn_handle;
    enabled = m_enabled ? 1u : 0u;
    pairing_allowed = m_pairing_allowed ? 1u : 0u;
    encrypted = m_encrypted ? 1u : 0u;
    notif_ready = notifications_ready_locked() ? 1u : 0u;
    suspended = m_suspended ? 1u : 0u;
    protocol_mode = m_protocol_mode;
    led_state = m_led_state;
    queue_count = m_queue_count;
    CRITICAL_REGION_EXIT();

    bool bonded = false;
    if (conn_handle != BLE_CONN_HANDLE_INVALID) {
        pm_peer_id_t peer_id = PM_PEER_ID_INVALID;
        bonded = pm_peer_id_get(conn_handle, &peer_id) == NRF_SUCCESS &&
                 peer_id != PM_PEER_ID_INVALID;
    }

    status[0] = BLE_HID_KEYBOARD_PROTOCOL_VERSION;
    status[1] = enabled;
    status[2] = pairing_allowed;
    status[3] = conn_handle != BLE_CONN_HANDLE_INVALID ? 1u : 0u;
    status[4] = encrypted;
    status[5] = bonded ? 1u : 0u;
    status[6] = notif_ready;
    status[7] = suspended;
    status[8] = protocol_mode;
    status[9] = led_state;
    status[10] = queue_count;
}

bool ble_hid_keyboard_is_active(void) {
    return m_initialized && (m_enabled || m_pairing_allowed);
}

bool ble_hid_keyboard_pairing_allowed(void) {
    return m_initialized && m_pairing_allowed;
}
