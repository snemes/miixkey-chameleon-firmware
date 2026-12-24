#ifndef BLE_MAIN_H
#define BLE_MAIN_H

#include "ble_bas.h"
#include "ble_gatts.h"
#include "ble_nus.h"
#include "nrfx_saadc.h"

#define BLE_RADIO_CONTROL_PROTOCOL_VERSION  1u
#define BLE_RADIO_CONTROL_STATUS_SIZE       3u

#define BLE_SECURITY_STATUS_PROTOCOL_VERSION 1u
#define BLE_SECURITY_STATUS_SIZE            16u

/* BLE link/security states reported in byte 1 of the security status. */
#define BLE_SECURITY_STATE_IDLE             0u  /* No link since boot. */
#define BLE_SECURITY_STATE_CONNECTED        1u  /* Link up, no security procedure yet. */
#define BLE_SECURITY_STATE_SEC_REQUESTED    2u  /* Device-initiated security request (not used). */
#define BLE_SECURITY_STATE_PARAMS_REQUESTED 3u  /* Central started pairing. */
#define BLE_SECURITY_STATE_PASSKEY_DISPLAY  4u  /* Passkey shown, waiting for the central. */
#define BLE_SECURITY_STATE_LESC_DHKEY       5u  /* LESC DHKey calculation requested. */
#define BLE_SECURITY_STATE_SECURED          7u  /* Link encrypted (level >= 2). */
#define BLE_SECURITY_STATE_FAILED           8u  /* Pairing/encryption failed. */
#define BLE_SECURITY_STATE_DISCONNECTED     9u  /* Link dropped. */

/* Passkey check results reported in byte 7 of the security status. */
#define BLE_SECURITY_PASSKEY_NONE           0u
#define BLE_SECURITY_PASSKEY_MATCH          1u
#define BLE_SECURITY_PASSKEY_MISMATCH       2u

extern uint16_t batt_lvl_in_milli_volts;
extern uint8_t percentage_batt_lvl;

typedef void (*lf_adc_callback_t)(nrf_saadc_value_t *, size_t);

void ble_slave_init(void);
void advertising_start(bool erase_bonds);
void advertising_stop(void);
void delete_bonds_all(void);
void nus_data_response(uint8_t *p_data, uint16_t length);
bool is_nus_working(void);
void set_ble_connect_key(uint8_t *key);
void ble_main_ensure_advertising(void);
void ble_main_set_hid_advertising(bool hid_enabled);
uint32_t ble_main_radio_configure(bool enabled);
/* Status bytes: protocol version, radio enabled, link connected. */
void ble_main_radio_get_status(uint8_t status[BLE_RADIO_CONTROL_STATUS_SIZE]);
/* Status bytes (multi-byte fields big-endian):
 *  [0]      protocol version
 *  [1]      BLE_SECURITY_STATE_*
 *  [2]      last disconnect HCI reason
 *  [3]      last BLE_GAP_EVT_AUTH_STATUS auth_status (0xFF = none)
 *  [4]      security mode of the link
 *  [5]      security level of the link
 *  [6]      last Peer Manager failure source (0xFF = none)
 *  [7]      BLE_SECURITY_PASSKEY_*
 *  [8..11] last pm_conn_secure() result (0xFFFFFFFF = never called)
 *  [12..13] last Peer Manager error (0xFFFF = none)
 *  [14..15] event counter, incremented on every state change */
void ble_main_security_get_status(uint8_t status[BLE_SECURITY_STATUS_SIZE]);

void register_lf_adc_callback(lf_adc_callback_t cb);
void unregister_lf_adc_callback(void);

#endif
