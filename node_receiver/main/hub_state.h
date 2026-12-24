#pragma once
#include "esp_err.h"
#include "protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t cfg_seq;
    uint32_t sleep_interval_s;
    int8_t   tx_power_qdbm;
    uint8_t  flags;
    uint8_t  stay_awake_s;
    bool     pending;
} hub_cfg_t;

typedef struct {
    bool     time_synced;
    uint32_t now_s;
    uint32_t rx_uptime_s;

    bool     has_sample;
    uint32_t last_rx_s;
    uint8_t  node_id;
    uint32_t seq;
    uint32_t rx_count;
    uint32_t missed_seq;
    int16_t  temp_c_x100;
    uint16_t rh_x100;
    uint16_t vbat_mv;
    int8_t   rssi_dbm;
    uint8_t  reset_reason;
    uint8_t  flags;
    uint32_t node_uptime_s;
    uint32_t wake_count;
    uint16_t prev_awake_ms;

    uint32_t ntp_backlog_len;
    uint32_t ntp_backlog_dropped;

    hub_cfg_t active_cfg;
    hub_cfg_t pending_cfg;
} hub_status_t;

void      hub_get_status(hub_status_t *out);
esp_err_t hub_set_pending_cfg(bool has_sleep, uint32_t sleep_s,
                              bool has_tx_pwr, int32_t tx_pwr_qdbm,
                              bool heater_pulse,
                              bool ota_hold,
                              bool has_stay_awake, uint32_t stay_awake_s,
                              bool reset_stats,
                              hub_cfg_t *out_active,
                              hub_cfg_t *out_pending);
