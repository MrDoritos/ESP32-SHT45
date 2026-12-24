#include "defaults.h"
#include "hub_state.h"
#include "httpd_api.h"
#include "protocol.h"
#include "secrets.h"
#include "storage.h"

#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mdns.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

static const char *TAG = "node_receiver";

#define NVS_NS           "receiver"
#define RX_QUEUE_DEPTH   16u

typedef struct {
    telemetry_pkt_t pkt;
    int8_t          rssi_dbm;
    int64_t         mono_us;
} rx_msg_t;

typedef struct {
    telemetry_pkt_t pkt;
    int8_t          rssi_dbm;
    uint32_t        mono_s;
} backlog_entry_t;

static const uint8_t s_node_a_mac[6] = NODE_A_MAC;
static const uint8_t s_pmk[16]       = ESPNOW_PMK_KEY;
static const uint8_t s_lmk[16]       = ESPNOW_LMK_KEY;

static QueueHandle_t s_rx_queue = NULL;
static portMUX_TYPE  s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static ack_cfg_pkt_t s_ack_cache;
static hub_status_t  s_status;
static bool          s_seen_seq = false;
static uint32_t      s_last_seq = 0;
static int64_t       s_boot_us  = 0;

/* RAM backlog for telemetry arriving before SNTP locks. */
static backlog_entry_t s_backlog[NTP_BACKLOG_CAPACITY];
static uint32_t s_backlog_head = 0;
static uint32_t s_backlog_len  = 0;
static uint32_t s_backlog_dropped = 0;

static esp_timer_handle_t s_reconnect_timer = NULL;

static bool wall_time_synced(uint32_t *out_now_s)
{
    time_t now = time(NULL);
    bool synced = (now >= (time_t)VALID_UNIX_TS_MIN);
    if (out_now_s) {
        *out_now_s = synced ? (uint32_t)now : 0u;
    }
    return synced;
}

static void refresh_ack_cache_locked(const hub_cfg_t *cfg)
{
    s_ack_cache.ver = PROTO_VER;
    s_ack_cache.flags = cfg->flags;
    s_ack_cache.cfg_seq = cfg->cfg_seq;
    s_ack_cache.sleep_interval_s = clamp_sleep_interval_s(cfg->sleep_interval_s);
    s_ack_cache.tx_power_qdbm = clamp_tx_power_qdbm(cfg->tx_power_qdbm);
    s_ack_cache.stay_awake_s = cfg->stay_awake_s;
    s_ack_cache.reserved = 0u;
}

static void nvs_load_cfg(hub_cfg_t *active, hub_cfg_t *pending)
{
    active->cfg_seq = 1u;
    active->sleep_interval_s = SLEEP_INTERVAL_DEFAULT_S;
    active->tx_power_qdbm = TX_PWR_QDBM_DEFAULT;
    active->flags = 0u;
    active->stay_awake_s = 0u;
    active->pending = false;
    *pending = *active;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint16_t a_seq = active->cfg_seq, p_seq = pending->cfg_seq;
    uint32_t a_sleep = active->sleep_interval_s, p_sleep = pending->sleep_interval_s;
    int8_t a_pwr = active->tx_power_qdbm, p_pwr = pending->tx_power_qdbm;
    uint8_t p_flags = 0, p_stay = 0, p_pend = 0;

    (void)nvs_get_u16(h, "a_seq", &a_seq);
    (void)nvs_get_u32(h, "a_sleep", &a_sleep);
    (void)nvs_get_i8(h, "a_pwr", &a_pwr);

    (void)nvs_get_u16(h, "p_seq", &p_seq);
    (void)nvs_get_u32(h, "p_sleep", &p_sleep);
    (void)nvs_get_i8(h, "p_pwr", &p_pwr);
    (void)nvs_get_u8(h, "p_flags", &p_flags);
    (void)nvs_get_u8(h, "p_stay", &p_stay);
    (void)nvs_get_u8(h, "p_pend", &p_pend);
    nvs_close(h);

    active->cfg_seq = (a_seq == 0u) ? 1u : a_seq;
    active->sleep_interval_s = clamp_sleep_interval_s(a_sleep);
    active->tx_power_qdbm = clamp_tx_power_qdbm(a_pwr);

    pending->cfg_seq = (p_seq == 0u) ? active->cfg_seq : p_seq;
    pending->sleep_interval_s = clamp_sleep_interval_s(p_sleep);
    pending->tx_power_qdbm = clamp_tx_power_qdbm(p_pwr);
    pending->flags = p_flags;
    pending->stay_awake_s = p_stay;
    pending->pending = (p_pend != 0u);
}

static void nvs_save_cfg(const hub_cfg_t *active, const hub_cfg_t *pending)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed");
        return;
    }
    nvs_set_u16(h, "a_seq", active->cfg_seq);
    nvs_set_u32(h, "a_sleep", active->sleep_interval_s);
    nvs_set_i8(h, "a_pwr", active->tx_power_qdbm);

    nvs_set_u16(h, "p_seq", pending->cfg_seq);
    nvs_set_u32(h, "p_sleep", pending->sleep_interval_s);
    nvs_set_i8(h, "p_pwr", pending->tx_power_qdbm);
    nvs_set_u8(h, "p_flags", pending->flags);
    nvs_set_u8(h, "p_stay", pending->stay_awake_s);
    nvs_set_u8(h, "p_pend", pending->pending ? 1u : 0u);
    nvs_commit(h);
    nvs_close(h);
}

void hub_get_status(hub_status_t *out)
{
    if (!out) {
        return;
    }
    uint32_t now_s = 0;
    bool synced = wall_time_synced(&now_s);
    uint32_t rx_up = (uint32_t)((esp_timer_get_time() - s_boot_us) / 1000000LL);

    portENTER_CRITICAL(&s_state_mux);
    *out = s_status;
    out->ntp_backlog_len = s_backlog_len;
    out->ntp_backlog_dropped = s_backlog_dropped;
    portEXIT_CRITICAL(&s_state_mux);

    out->time_synced = synced;
    out->now_s = now_s;
    out->rx_uptime_s = rx_up;
}

esp_err_t hub_set_pending_cfg(bool has_sleep, uint32_t sleep_s,
                              bool has_tx_pwr, int32_t tx_pwr_qdbm,
                              bool heater_pulse,
                              bool ota_hold,
                              bool has_stay_awake, uint32_t stay_awake_s,
                              bool reset_stats,
                              hub_cfg_t *out_active,
                              hub_cfg_t *out_pending)
{
    hub_cfg_t active, pending;

    portENTER_CRITICAL(&s_state_mux);
    active = s_status.active_cfg;
    pending = s_status.pending_cfg;

    if (has_sleep) {
        pending.sleep_interval_s = clamp_sleep_interval_s(sleep_s);
    }
    if (has_tx_pwr) {
        pending.tx_power_qdbm = clamp_tx_power_qdbm(tx_pwr_qdbm);
    }

    uint8_t flags = pending.flags;
    if (heater_pulse) {
        flags |= CFG_FLAG_HEATER_PULSE;
    }
    if (ota_hold) {
        flags |= CFG_FLAG_OTA_HOLD;
        pending.stay_awake_s = has_stay_awake
                                   ? (uint8_t)(stay_awake_s > STAY_AWAKE_MAX_S ? STAY_AWAKE_MAX_S : stay_awake_s)
                                   : STAY_AWAKE_DEFAULT_S;
    } else if (has_stay_awake) {
        pending.stay_awake_s = (uint8_t)(stay_awake_s > STAY_AWAKE_MAX_S ? STAY_AWAKE_MAX_S : stay_awake_s);
    }
    if (reset_stats) {
        flags |= CFG_FLAG_RESET_STATS;
    }

    pending.flags = flags;
    pending.cfg_seq = cfg_seq_next(pending.cfg_seq);
    pending.pending = true;

    s_status.pending_cfg = pending;
    refresh_ack_cache_locked(&pending);
    portEXIT_CRITICAL(&s_state_mux);

    nvs_save_cfg(&active, &pending);

    if (out_active) {
        *out_active = active;
    }
    if (out_pending) {
        *out_pending = pending;
    }
    ESP_LOGI(TAG, "Queued pending cfg_seq=%u sleep=%u pwr=%d flags=0x%02x stay=%u",
             (unsigned)pending.cfg_seq,
             (unsigned)pending.sleep_interval_s,
             (int)pending.tx_power_qdbm,
             (unsigned)pending.flags,
             (unsigned)pending.stay_awake_s);
    return ESP_OK;
}

static void append_sample_to_ringbuf(const telemetry_pkt_t *pkt, int8_t rssi_dbm, uint32_t ts_s)
{
    sample_rec_t rec = {
        .ts_s = ts_s,
        .temp_c_x100 = pkt->temp_c_x100,
        .rh_x100 = pkt->rh_x100,
        .vbat_mv = pkt->vbat_mv,
        .seq_lo = (uint16_t)(pkt->seq & 0xFFFFu),
        .rssi_dbm = rssi_dbm,
        .flags = proto_pack_record_flags(pkt->flags, pkt->reset_reason),
        .crc16 = 0u,
    };
    storage_err_t err = storage_append(&rec);
    if (err != STORAGE_OK) {
        ESP_LOGW(TAG, "storage_append failed: %d", (int)err);
    }
}

static void flush_ntp_backlog_if_synced(void)
{
    uint32_t now_s = 0;
    if (!wall_time_synced(&now_s) || s_backlog_len == 0) {
        return;
    }
    uint32_t now_mono_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    ESP_LOGI(TAG, "SNTP synced; flushing %u backlogged samples", (unsigned)s_backlog_len);

    for (;;) {
        backlog_entry_t entry;
        bool have_entry = false;
        portENTER_CRITICAL(&s_state_mux);
        if (s_backlog_len > 0) {
            uint32_t idx = (s_backlog_head + NTP_BACKLOG_CAPACITY - s_backlog_len) % NTP_BACKLOG_CAPACITY;
            entry = s_backlog[idx];
            s_backlog_len--;
            have_entry = true;
        }
        portEXIT_CRITICAL(&s_state_mux);
        if (!have_entry) {
            break;
        }

        uint32_t age_s = (now_mono_s >= entry.mono_s) ? (now_mono_s - entry.mono_s) : 0u;
        uint32_t ts_s = (now_s > age_s) ? (now_s - age_s) : now_s;
        append_sample_to_ringbuf(&entry.pkt, entry.rssi_dbm, ts_s);
    }
}

static void push_ntp_backlog(const telemetry_pkt_t *pkt, int8_t rssi_dbm, uint32_t mono_s)
{
    portENTER_CRITICAL(&s_state_mux);
    s_backlog[s_backlog_head].pkt = *pkt;
    s_backlog[s_backlog_head].rssi_dbm = rssi_dbm;
    s_backlog[s_backlog_head].mono_s = mono_s;
    s_backlog_head = (s_backlog_head + 1u) % NTP_BACKLOG_CAPACITY;
    if (s_backlog_len < NTP_BACKLOG_CAPACITY) {
        s_backlog_len++;
    } else {
        s_backlog_dropped++;
    }
    portEXIT_CRITICAL(&s_state_mux);
}

static void storage_task(void *arg)
{
    (void)arg;
    rx_msg_t msg;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &msg, pdMS_TO_TICKS(5000)) == pdTRUE) {
            uint32_t now_s = 0;
            bool synced = wall_time_synced(&now_s);
            uint32_t mono_s = (uint32_t)(msg.mono_us / 1000000LL);

            bool cfg_dirty = false;
            hub_cfg_t active_copy, pending_copy;

            portENTER_CRITICAL(&s_state_mux);
            if (!s_seen_seq || msg.pkt.seq != s_last_seq) {
                s_status.rx_count++;
            }
            if (s_seen_seq && msg.pkt.seq > s_last_seq + 1u) {
                s_status.missed_seq += (msg.pkt.seq - s_last_seq - 1u);
            }
            s_seen_seq = true;
            s_last_seq = msg.pkt.seq;

            s_status.has_sample = true;
            s_status.last_rx_s = synced ? now_s : 0u;
            s_status.node_id = msg.pkt.node_id;
            s_status.seq = msg.pkt.seq;
            s_status.temp_c_x100 = msg.pkt.temp_c_x100;
            s_status.rh_x100 = msg.pkt.rh_x100;
            s_status.vbat_mv = msg.pkt.vbat_mv;
            s_status.rssi_dbm = msg.rssi_dbm;
            s_status.reset_reason = msg.pkt.reset_reason;
            s_status.flags = msg.pkt.flags;
            s_status.node_uptime_s = msg.pkt.node_uptime_s;
            s_status.wake_count = msg.pkt.wake_count;
            s_status.prev_awake_ms = msg.pkt.prev_awake_ms;

            if (s_status.pending_cfg.pending
                && msg.pkt.cfg_seq_ack == s_status.pending_cfg.cfg_seq) {
                s_status.active_cfg.cfg_seq = s_status.pending_cfg.cfg_seq;
                s_status.active_cfg.sleep_interval_s = s_status.pending_cfg.sleep_interval_s;
                s_status.active_cfg.tx_power_qdbm = s_status.pending_cfg.tx_power_qdbm;
                s_status.active_cfg.flags = 0u;
                s_status.active_cfg.stay_awake_s = 0u;
                s_status.active_cfg.pending = false;

                s_status.pending_cfg.flags = 0u;
                s_status.pending_cfg.stay_awake_s = 0u;
                s_status.pending_cfg.pending = false;
                refresh_ack_cache_locked(&s_status.pending_cfg);
                cfg_dirty = true;
            }
            active_copy = s_status.active_cfg;
            pending_copy = s_status.pending_cfg;
            portEXIT_CRITICAL(&s_state_mux);

            if (cfg_dirty) {
                nvs_save_cfg(&active_copy, &pending_copy);
                ESP_LOGI(TAG, "Node A ACKed cfg_seq=%u", (unsigned)active_copy.cfg_seq);
            }

            if (synced) {
                flush_ntp_backlog_if_synced();
                append_sample_to_ringbuf(&msg.pkt, msg.rssi_dbm, now_s);
            } else {
                push_ntp_backlog(&msg.pkt, msg.rssi_dbm, mono_s);
            }

            ESP_LOGI(TAG, "RX seq=%u T=%.2fC RH=%.2f%% Vbat=%u rssi=%d",
                     (unsigned)msg.pkt.seq,
                     msg.pkt.temp_c_x100 / 100.0,
                     msg.pkt.rh_x100 / 100.0,
                     (unsigned)msg.pkt.vbat_mv,
                     (int)msg.rssi_dbm);
        } else {
            flush_ntp_backlog_if_synced();
        }
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len)
{
    if (!recv_info || !recv_info->src_addr || !data) {
        return;
    }
    if (memcmp(recv_info->src_addr, s_node_a_mac, 6) != 0) {
        return;
    }
    if (data_len != (int)sizeof(telemetry_pkt_t)) {
        return;
    }

    rx_msg_t msg;
    memcpy(&msg.pkt, data, sizeof(msg.pkt));
    if (msg.pkt.ver != PROTO_VER) {
        return;
    }
    msg.rssi_dbm = recv_info->rx_ctrl ? recv_info->rx_ctrl->rssi : 0;
    msg.mono_us = esp_timer_get_time();

    /* Non-blocking push + immediate ACK queue before storage_task touches flash. */
    ack_cfg_pkt_t ack;
    portENTER_CRITICAL(&s_state_mux);
    ack = s_ack_cache;
    portEXIT_CRITICAL(&s_state_mux);

    (void)esp_now_send(s_node_a_mac, (const uint8_t *)&ack, sizeof(ack));
    if (s_rx_queue) {
        (void)xQueueSend(s_rx_queue, &msg, 0);
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void espnow_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    (void)status;
}
#else
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    (void)mac_addr;
    (void)status;
}
#endif

static void reconnect_timer_cb(void *arg)
{
    (void)arg;
    (void)esp_wifi_connect();
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        (void)esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected; scheduling reconnect in 3s");
        if (s_reconnect_timer) {
            esp_timer_stop(s_reconnect_timer);
            esp_timer_start_once(s_reconnect_timer, 3000000ULL);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        /* Re-assert modem sleep disabled after STA association. */
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
    }
}

static void init_mdns(void)
{
    ESP_ERROR_CHECK(mdns_init());
    ESP_ERROR_CHECK(mdns_hostname_set(MDNS_HOSTNAME));
    ESP_ERROR_CHECK(mdns_instance_name_set(MDNS_INSTANCE_NAME));
    ESP_ERROR_CHECK(mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0));
    ESP_LOGI(TAG, "mDNS advertising http://%s.local", MDNS_HOSTNAME);
}

static void init_sntp(void)
{
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(SNTP_SERVER_PRIMARY);
    ESP_ERROR_CHECK(esp_netif_sntp_init(&cfg));
    ESP_LOGI(TAG, "SNTP started (%s)", SNTP_SERVER_PRIMARY);
}

void app_main(void)
{
    s_boot_us = esp_timer_get_time();

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    hub_cfg_t active, pending;
    nvs_load_cfg(&active, &pending);
    memset(&s_status, 0, sizeof(s_status));
    s_status.active_cfg = active;
    s_status.pending_cfg = pending;
    refresh_ack_cache_locked(&pending);

    ESP_ERROR_CHECK(storage_init());

    s_rx_queue = xQueueCreate(RX_QUEUE_DEPTH, sizeof(rx_msg_t));
    ESP_ERROR_CHECK(s_rx_queue ? ESP_OK : ESP_ERR_NO_MEM);

    const esp_timer_create_args_t timer_args = {
        .callback = reconnect_timer_cb,
        .name = "wifi_reconn",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_reconnect_timer));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)esp_netif_create_default_wifi_sta();

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t sta_cfg = {0};
    strncpy((char *)sta_cfg.sta.ssid, WIFI_SSID, sizeof(sta_cfg.sta.ssid) - 1);
    strncpy((char *)sta_cfg.sta.password, WIFI_PASSWORD, sizeof(sta_cfg.sta.password) - 1);
    sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    /* Keep radio awake so millisecond ESP-NOW frames are never missed. */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    ESP_ERROR_CHECK(esp_now_set_pmk(s_pmk));

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_node_a_mac, 6);
    memcpy(peer.lmk, s_lmk, 16);
    peer.channel = 0; /* track active STA channel automatically */
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = true;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    /* Lower priority than Wi-Fi/httpd so sector erases never starve ACK TX. */
    xTaskCreate(storage_task, "storage_task", 4096, NULL, 3, NULL);

    init_mdns();
    init_sntp();
    ESP_ERROR_CHECK(httpd_api_start());
}
