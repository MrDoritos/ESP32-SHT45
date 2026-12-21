#include "crc16.h"
#include "defaults.h"
#include "protocol.h"
#include "secrets.h"
#include "sht45.h"

#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#if CONFIG_NODE_ENABLE_VBAT_ADC
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#endif

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "node_sensor";

#define RTC_STATE_MAGIC   0x44425831u /* "DBX1" */
#define RTC_STATE_VERSION 1u
#define NVS_NS            "sensor"

#define NOTIF_ACK_RX      (1u << 0)

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t crc16;
    uint32_t seq;
    uint32_t node_uptime_s;
    uint32_t wake_count;
    uint32_t sleep_interval_s;
    uint16_t last_cfg_seq_ack;
    uint16_t prev_awake_ms;
    int8_t   tx_power_qdbm;
    uint8_t  channel;
    uint8_t  miss_count;
    uint8_t  next_tel_flags;
} rtc_state_t;

RTC_DATA_ATTR static rtc_state_t s_rtc;

static const uint8_t s_peer_mac[6] = NODE_B_MAC;
static const uint8_t s_pmk[16]     = ESPNOW_PMK_KEY;
static const uint8_t s_lmk[16]     = ESPNOW_LMK_KEY;

static TaskHandle_t s_main_task = NULL;
static portMUX_TYPE s_ack_mux   = portMUX_INITIALIZER_UNLOCKED;
static ack_cfg_pkt_t s_ack_pkt;
static bool s_ack_ready = false;

static void rtc_state_seal(rtc_state_t *st)
{
    st->magic = RTC_STATE_MAGIC;
    st->version = RTC_STATE_VERSION;
    st->crc16 = crc16_ccitt(&st->seq, sizeof(*st) - offsetof(rtc_state_t, seq));
}

static bool rtc_state_valid(const rtc_state_t *st)
{
    if (st->magic != RTC_STATE_MAGIC || st->version != RTC_STATE_VERSION) {
        return false;
    }
    uint16_t expected = crc16_ccitt(&st->seq, sizeof(*st) - offsetof(rtc_state_t, seq));
    return st->crc16 == expected;
}

static void nvs_load_config(rtc_state_t *st)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint32_t sleep_s = st->sleep_interval_s;
    int8_t pwr = st->tx_power_qdbm;
    uint8_t ch = st->channel;
    uint16_t cfg_seq = st->last_cfg_seq_ack;

    (void)nvs_get_u32(h, "sleep_s", &sleep_s);
    (void)nvs_get_i8(h, "tx_pwr", &pwr);
    (void)nvs_get_u8(h, "chan", &ch);
    (void)nvs_get_u16(h, "cfg_seq", &cfg_seq);
    nvs_close(h);

    st->sleep_interval_s = clamp_sleep_interval_s(sleep_s);
    st->tx_power_qdbm = clamp_tx_power_qdbm(pwr);
    st->channel = (ch >= 1 && ch <= 13) ? ch : (uint8_t)CONFIG_NODE_DEFAULT_CHANNEL;
    st->last_cfg_seq_ack = cfg_seq;
}

static void nvs_save_config_if_changed(uint32_t sleep_s, int8_t pwr, uint8_t ch, uint16_t cfg_seq)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed");
        return;
    }

    uint32_t cur_sleep = 0;
    int8_t cur_pwr = 0;
    uint8_t cur_ch = 0;
    uint16_t cur_seq = 0;
    bool dirty = false;

    if (nvs_get_u32(h, "sleep_s", &cur_sleep) != ESP_OK || cur_sleep != sleep_s) {
        nvs_set_u32(h, "sleep_s", sleep_s);
        dirty = true;
    }
    if (nvs_get_i8(h, "tx_pwr", &cur_pwr) != ESP_OK || cur_pwr != pwr) {
        nvs_set_i8(h, "tx_pwr", pwr);
        dirty = true;
    }
    if (nvs_get_u8(h, "chan", &cur_ch) != ESP_OK || cur_ch != ch) {
        nvs_set_u8(h, "chan", ch);
        dirty = true;
    }
    if (nvs_get_u16(h, "cfg_seq", &cur_seq) != ESP_OK || cur_seq != cfg_seq) {
        nvs_set_u16(h, "cfg_seq", cfg_seq);
        dirty = true;
    }

    if (dirty) {
        nvs_commit(h);
        ESP_LOGI(TAG, "NVS updated: sleep=%u pwr=%d ch=%u cfg_seq=%u",
                 (unsigned)sleep_s, (int)pwr, (unsigned)ch, (unsigned)cfg_seq);
    }
    nvs_close(h);
}

#if CONFIG_NODE_ENABLE_VBAT_ADC
static int cmp_int(const void *a, const void *b)
{
    int ia = *(const int *)a;
    int ib = *(const int *)b;
    return (ia > ib) - (ia < ib);
}

static uint16_t read_vbat_mv(void)
{
    adc_oneshot_unit_handle_t unit = NULL;
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_cfg, &unit) != ESP_OK) {
        return VBAT_UNPOPULATED_MV;
    }

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(unit, ADC_CHANNEL_0, &ch_cfg) != ESP_OK) {
        adc_oneshot_del_unit(unit);
        return VBAT_UNPOPULATED_MV;
    }

    adc_cali_handle_t cali = NULL;
    bool calibrated = false;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_0,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali) == ESP_OK) {
        calibrated = true;
    }
#endif

    /* 1 dummy read discards residual mux charge; then 16 samples spaced ~100 us. */
    int dummy = 0;
    (void)adc_oneshot_read(unit, ADC_CHANNEL_0, &dummy);

    int samples[16];
    for (int i = 0; i < 16; i++) {
        esp_rom_delay_us(100);
        int raw = 0;
        if (adc_oneshot_read(unit, ADC_CHANNEL_0, &raw) != ESP_OK) {
            raw = 0;
        }
        samples[i] = raw;
    }
    qsort(samples, 16, sizeof(int), cmp_int);

    /* Average the middle 8 readings (trimmed median filter). */
    int sum_raw = 0;
    for (int i = 4; i < 12; i++) {
        sum_raw += samples[i];
    }
    int med_raw = sum_raw / 8;

    int mv_adc = 0;
    if (calibrated && adc_cali_raw_to_voltage(cali, med_raw, &mv_adc) == ESP_OK) {
        /* calibrated mV at GPIO0 */
    } else {
        /* Fallback uncalibrated linear approximation */
        mv_adc = (med_raw * 2500) / 4095;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (cali) {
        adc_cali_delete_scheme_curve_fitting(cali);
    }
#endif
    adc_oneshot_del_unit(unit);

    /* 1M + 1M divider => multiply by 2, then apply DMM trim permille. */
    uint32_t vbat = (uint32_t)mv_adc * 2u;
    vbat = (vbat * (uint32_t)CONFIG_NODE_VBAT_TRIM_PERMILLE + 500u) / 1000u;
    if (vbat > 0xFFFEu) {
        vbat = 0xFFFEu;
    }
    return (uint16_t)vbat;
}
#else
static uint16_t read_vbat_mv(void)
{
    return VBAT_UNPOPULATED_MV;
}
#endif

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len)
{
    if (!recv_info || !recv_info->src_addr || !data) {
        return;
    }
    if (memcmp(recv_info->src_addr, s_peer_mac, 6) != 0) {
        return;
    }
    if (data_len != (int)sizeof(ack_cfg_pkt_t)) {
        return;
    }

    ack_cfg_pkt_t pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.ver != PROTO_VER) {
        return;
    }

    portENTER_CRITICAL(&s_ack_mux);
    s_ack_pkt = pkt;
    s_ack_ready = true;
    portEXIT_CRITICAL(&s_ack_mux);

    if (s_main_task) {
        xTaskNotify(s_main_task, NOTIF_ACK_RX, eSetBits);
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

static esp_err_t radio_init(uint8_t channel, int8_t tx_pwr_qdbm)
{
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    /* Skip Wi-Fi NVS persistence on every wake; keep RF PHY cal in phy_init. */
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = 0;

    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
    (void)esp_wifi_set_max_tx_power(tx_pwr_qdbm);

    err = esp_now_init();
    if (err != ESP_OK) {
        return err;
    }
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    ESP_ERROR_CHECK(esp_now_set_pmk(s_pmk));

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_peer_mac, 6);
    memcpy(peer.lmk, s_lmk, 16);
    peer.channel = channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = true;
    return esp_now_add_peer(&peer);
}

static void radio_set_channel(uint8_t ch)
{
    (void)esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_peer_mac, 6);
    memcpy(peer.lmk, s_lmk, 16);
    peer.channel = ch;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = true;
    (void)esp_now_mod_peer(&peer);
}

static void radio_deinit(void)
{
    (void)esp_now_deinit();
    (void)esp_wifi_stop();
    (void)esp_wifi_deinit();
}

static bool send_and_wait_ack(const telemetry_pkt_t *pkt, uint32_t timeout_ms, ack_cfg_pkt_t *out_ack)
{
    portENTER_CRITICAL(&s_ack_mux);
    s_ack_ready = false;
    portEXIT_CRITICAL(&s_ack_mux);
    xTaskNotifyStateClear(s_main_task);

    if (esp_now_send(s_peer_mac, (const uint8_t *)pkt, sizeof(*pkt)) != ESP_OK) {
        return false;
    }

    uint32_t notif = 0;
    if (xTaskNotifyWait(0, NOTIF_ACK_RX, &notif, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        portENTER_CRITICAL(&s_ack_mux);
        bool ok = s_ack_ready;
        if (ok && out_ack) {
            *out_ack = s_ack_pkt;
        }
        portEXIT_CRITICAL(&s_ack_mux);
        return ok;
    }
    return false;
}

static void configure_wake_sources(uint32_t sleep_interval_s)
{
    uint64_t sleep_us = (uint64_t)sleep_interval_s * 1000000ULL;
    esp_sleep_enable_timer_wakeup(sleep_us);

#if CONFIG_NODE_ENABLE_WAKE_BUTTON
    gpio_config_t btn = {
        .pin_bit_mask = (1ULL << GPIO_NUM_4),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn);
    /* ESP32-C3 has no separate rtc_gpio_pullup_en API; use gpio_pullup_en(). */
    gpio_pullup_en(GPIO_NUM_4);
    esp_deep_sleep_enable_gpio_wakeup(1ULL << GPIO_NUM_4, ESP_GPIO_WAKEUP_GPIO_LOW);
#endif
}

void app_main(void)
{
    const int64_t t0_us = esp_timer_get_time();
    s_main_task = xTaskGetCurrentTaskHandle();

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    esp_reset_reason_t reset_reason = esp_reset_reason();

    if (!rtc_state_valid(&s_rtc)) {
        memset(&s_rtc, 0, sizeof(s_rtc));
        s_rtc.sleep_interval_s = clamp_sleep_interval_s(CONFIG_NODE_DEFAULT_SLEEP_S);
        s_rtc.tx_power_qdbm = clamp_tx_power_qdbm(CONFIG_NODE_DEFAULT_TX_PWR_QDBM);
        s_rtc.channel = (uint8_t)CONFIG_NODE_DEFAULT_CHANNEL;
        nvs_load_config(&s_rtc);
    }

    int16_t temp_x100 = 0;
    uint16_t rh_x100 = 0;
    esp_err_t sht_err = sht45_read(&temp_x100, &rh_x100);
    if (sht_err != ESP_OK) {
        ESP_LOGW(TAG, "SHT45 read failed: %s", esp_err_to_name(sht_err));
    }

    /* Read ADC before starting Wi-Fi for lowest noise & RF coupling. */
    uint16_t vbat_mv = read_vbat_mv();

    uint8_t tel_flags = s_rtc.next_tel_flags;
    s_rtc.next_tel_flags = 0u;
#if CONFIG_NODE_ENABLE_VBAT_ADC
    if (vbat_mv != VBAT_UNPOPULATED_MV) {
        tel_flags |= TEL_FLAG_DIVIDER_EN;
    }
#endif
    if (reset_reason == ESP_RST_BROWNOUT) {
        tel_flags |= TEL_FLAG_BROWNOUT_RST;
    }

    telemetry_pkt_t pkt = {
        .ver = PROTO_VER,
        .node_id = (uint8_t)CONFIG_NODE_ID,
        .reset_reason = (uint8_t)reset_reason,
        .flags = tel_flags,
        .seq = s_rtc.seq,
        .temp_c_x100 = temp_x100,
        .rh_x100 = rh_x100,
        .vbat_mv = vbat_mv,
        .cfg_seq_ack = s_rtc.last_cfg_seq_ack,
        .node_uptime_s = s_rtc.node_uptime_s,
        .wake_count = s_rtc.wake_count,
        .tx_pwr_qdbm = s_rtc.tx_power_qdbm,
        .reserved = 0u,
        .prev_awake_ms = s_rtc.prev_awake_ms,
    };

    bool got_ack = false;
    bool scanned = false;
    ack_cfg_pkt_t ack = {0};

    if (radio_init(s_rtc.channel, s_rtc.tx_power_qdbm) == ESP_OK) {
        got_ack = send_and_wait_ack(&pkt, ACK_LISTEN_TIMEOUT_MS, &ack);

        if (!got_ack) {
            if (s_rtc.miss_count < UINT8_MAX) {
                s_rtc.miss_count++;
            }
            if (s_rtc.miss_count >= CHAN_SCAN_MISS_THRESHOLD) {
                static const uint8_t sweep_order[] = {
                    1, 6, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13
                };
                for (size_t i = 0; i < sizeof(sweep_order); i++) {
                    uint8_t ch = sweep_order[i];
                    if (ch == s_rtc.channel) {
                        continue;
                    }
                    radio_set_channel(ch);
                    if (send_and_wait_ack(&pkt, 40, &ack)) {
                        s_rtc.channel = ch;
                        got_ack = true;
                        scanned = true;
                        break;
                    }
                }
            }
        }
        radio_deinit();
    } else {
        ESP_LOGE(TAG, "radio_init failed");
    }

    sht45_pins_release_for_sleep();

    bool do_heater = false;
    bool do_reset_stats = false;
    uint8_t hold_s = 0;

    if (got_ack) {
        s_rtc.miss_count = 0u;
        if (scanned) {
            s_rtc.next_tel_flags |= TEL_FLAG_CHAN_SCANNED;
        }
        if (ack.cfg_seq != 0u && ack.cfg_seq != s_rtc.last_cfg_seq_ack) {
            s_rtc.sleep_interval_s = clamp_sleep_interval_s(ack.sleep_interval_s);
            s_rtc.tx_power_qdbm = clamp_tx_power_qdbm(ack.tx_power_qdbm);
            s_rtc.last_cfg_seq_ack = ack.cfg_seq;

            if (ack.flags & CFG_FLAG_HEATER_PULSE) {
                do_heater = true;
            }
            if (ack.flags & CFG_FLAG_RESET_STATS) {
                do_reset_stats = true;
            }
            if (ack.flags & CFG_FLAG_OTA_HOLD) {
                hold_s = ack.stay_awake_s;
            }
        }
        /* Write NVS only when persistent values actually changed. */
        nvs_save_config_if_changed(s_rtc.sleep_interval_s,
                                   s_rtc.tx_power_qdbm,
                                   s_rtc.channel,
                                   s_rtc.last_cfg_seq_ack);
    }

    if (do_heater) {
        if (sht45_heater_pulse() == ESP_OK) {
            s_rtc.next_tel_flags |= TEL_FLAG_HEATER_RAN;
        }
    }

    if (do_reset_stats) {
        s_rtc.node_uptime_s = 0u;
        s_rtc.wake_count = 0u;
    }

    if (hold_s > 0u) {
        ESP_LOGW(TAG, "OTA/debug hold window: staying awake for %u s", (unsigned)hold_s);
        vTaskDelay(pdMS_TO_TICKS((uint32_t)hold_s * 1000u));
    }

    int64_t elapsed_ms = (esp_timer_get_time() - t0_us) / 1000;
    if (elapsed_ms < 0) {
        elapsed_ms = 0;
    } else if (elapsed_ms > 65535) {
        elapsed_ms = 65535;
    }

    s_rtc.prev_awake_ms = (uint16_t)elapsed_ms;
    s_rtc.node_uptime_s += s_rtc.sleep_interval_s + (uint32_t)(elapsed_ms / 1000);
    s_rtc.wake_count++;
    s_rtc.seq++;
    rtc_state_seal(&s_rtc);

    configure_wake_sources(s_rtc.sleep_interval_s);
    esp_deep_sleep_start();
}
