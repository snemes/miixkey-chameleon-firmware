#ifndef BLE_MAIN_H
#define BLE_MAIN_H

#include "ble_bas.h"
#include "ble_gatts.h"
#include "ble_nus.h"
#include "nrfx_saadc.h"

#define BLE_RADIO_CONTROL_PROTOCOL_VERSION  1u
#define BLE_RADIO_CONTROL_STATUS_SIZE       3u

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

void register_lf_adc_callback(lf_adc_callback_t cb);
void unregister_lf_adc_callback(void);

#endif
