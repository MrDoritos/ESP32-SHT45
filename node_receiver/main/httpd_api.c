#include "httpd_api.h"
#include "defaults.h"
#include "hub_state.h"
#include "protocol.h"
#include "storage.h"

#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "httpd_api";

extern const uint8_t index_html_gz_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_html_gz_end[]   asm("_binary_index_html_gz_end");

static esp_err_t send_json_obj(httpd_req_t *req, cJSON *obj, const char *status)
{
    char *body = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }
    if (status) {
        httpd_resp_set_status(req, status);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body);
    cJSON_free(body);
    return err;
}

static cJSON *cfg_to_json(const hub_cfg_t *c, bool include_pending_fields)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) {
        return NULL;
    }
    if (include_pending_fields) {
        cJSON_AddBoolToObject(o, "pending", c->pending);
    }
    cJSON_AddNumberToObject(o, "cfg_seq", c->cfg_seq);
    cJSON_AddNumberToObject(o, "sleep_interval_s", c->sleep_interval_s);
    cJSON_AddNumberToObject(o, "tx_power_qdbm", c->tx_power_qdbm);
    if (include_pending_fields) {
        cJSON_AddNumberToObject(o, "flags", c->flags);
        cJSON_AddNumberToObject(o, "stay_awake_s", c->stay_awake_s);
    }
    return o;
}

static esp_err_t handle_index(httpd_req_t *req)
{
    size_t gz_len = (size_t)(index_html_gz_end - index_html_gz_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=300");
    return httpd_resp_send(req, (const char *)index_html_gz_start, (ssize_t)gz_len);
}

static esp_err_t handle_status(httpd_req_t *req)
{
    hub_status_t st;
    hub_get_status(&st);

    storage_stats_t sstat = {0};
    (void)storage_stats(&sstat);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
    }

    cJSON_AddBoolToObject(root, "time_synced", st.time_synced);
    cJSON_AddNumberToObject(root, "now_s", st.now_s);
    cJSON_AddBoolToObject(root, "has_sample", st.has_sample);
    cJSON_AddNumberToObject(root, "last_rx_s", st.last_rx_s);
    cJSON_AddNumberToObject(root, "node_id", st.node_id);
    cJSON_AddNumberToObject(root, "seq", st.seq);
    cJSON_AddNumberToObject(root, "rx_count", st.rx_count);
    cJSON_AddNumberToObject(root, "missed_seq", st.missed_seq);
    uint64_t expected_pkts = (uint64_t)st.rx_count + (uint64_t)st.missed_seq;
    double comm_err_pct = (expected_pkts > 0u)
                              ? ((double)st.missed_seq * 100.0 / (double)expected_pkts)
                              : 0.0;
    cJSON_AddNumberToObject(root, "comm_err_pct", comm_err_pct);

    if (st.has_sample) {
        cJSON_AddNumberToObject(root, "temp_c", st.temp_c_x100 / 100.0);
        cJSON_AddNumberToObject(root, "rh_pct", st.rh_x100 / 100.0);
        if (st.vbat_mv == VBAT_UNPOPULATED_MV) {
            cJSON_AddNullToObject(root, "vbat_mv");
        } else {
            cJSON_AddNumberToObject(root, "vbat_mv", st.vbat_mv);
        }
    } else {
        cJSON_AddNullToObject(root, "temp_c");
        cJSON_AddNullToObject(root, "rh_pct");
        cJSON_AddNullToObject(root, "vbat_mv");
    }

    cJSON_AddNumberToObject(root, "rssi_dbm", st.rssi_dbm);
    cJSON_AddNumberToObject(root, "reset_reason", st.reset_reason);
    cJSON_AddNumberToObject(root, "flags", st.flags);
    cJSON_AddNumberToObject(root, "node_uptime_s", st.node_uptime_s);
    cJSON_AddNumberToObject(root, "rx_uptime_s", st.rx_uptime_s);
    cJSON_AddNumberToObject(root, "wake_count", st.wake_count);
    cJSON_AddNumberToObject(root, "prev_awake_ms", st.prev_awake_ms);
    cJSON_AddNumberToObject(root, "ntp_backlog_len", st.ntp_backlog_len);
    cJSON_AddNumberToObject(root, "ntp_backlog_dropped", st.ntp_backlog_dropped);

    cJSON *storage_obj = cJSON_AddObjectToObject(root, "storage");
    cJSON_AddNumberToObject(storage_obj, "sectors_total", sstat.sectors_total);
    cJSON_AddNumberToObject(storage_obj, "records_used", sstat.records_used);
    cJSON_AddNumberToObject(storage_obj, "records_capacity", sstat.records_capacity);
    double pct_used = (sstat.records_capacity > 0)
                          ? ((double)sstat.records_used * 100.0 / (double)sstat.records_capacity)
                          : 0.0;
    uint32_t remaining = (sstat.records_capacity > sstat.records_used)
                             ? (sstat.records_capacity - sstat.records_used)
                             : 0u;
    uint32_t interval_s = clamp_sleep_interval_s(st.active_cfg.sleep_interval_s);
    double est_days = ((double)remaining * (double)interval_s) / 86400.0;
    cJSON_AddNumberToObject(storage_obj, "pct_used", pct_used);
    cJSON_AddNumberToObject(storage_obj, "est_days_remaining", est_days);
    cJSON_AddNumberToObject(storage_obj, "corrupt_slots_skipped", sstat.corrupt_slots_skipped);
    cJSON_AddNumberToObject(storage_obj, "oldest_ts_s", sstat.oldest_ts_s);
    cJSON_AddNumberToObject(storage_obj, "newest_ts_s", sstat.newest_ts_s);

    cJSON *cfg_obj = cJSON_AddObjectToObject(root, "config");
    cJSON_AddItemToObject(cfg_obj, "active", cfg_to_json(&st.active_cfg, false));
    cJSON_AddItemToObject(cfg_obj, "pending", cfg_to_json(&st.pending_cfg, true));

    return send_json_obj(req, root, "200 OK");
}

static uint32_t parse_query_u32(const char *query, const char *key, uint32_t def_val)
{
    char val[32];
    if (httpd_query_key_value(query, key, val, sizeof(val)) == ESP_OK) {
        char *end = NULL;
        unsigned long v = strtoul(val, &end, 10);
        if (end != val && *end == '\0') {
            return (uint32_t)v;
        }
    }
    return def_val;
}

static esp_err_t handle_history(httpd_req_t *req)
{
    hub_status_t st;
    hub_get_status(&st);

    storage_stats_t sstat = {0};
    (void)storage_stats(&sstat);

    uint32_t default_to = st.time_synced ? st.now_s : sstat.newest_ts_s;
    uint32_t default_from = (default_to > 86400u) ? (default_to - 86400u) : 0u;
    uint32_t from_ts = default_from;
    uint32_t to_ts = default_to;
    uint32_t max_points = 400u;

    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < 256) {
        char qbuf[256];
        if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
            from_ts = parse_query_u32(qbuf, "from", default_from);
            to_ts = parse_query_u32(qbuf, "to", default_to);
            max_points = parse_query_u32(qbuf, "max_points", 400u);
        }
    }

    if (max_points < 10u) {
        max_points = 10u;
    } else if (max_points > 2000u) {
        max_points = 2000u;
    }
    if (from_ts > to_ts) {
        uint32_t tmp = from_ts;
        from_ts = to_ts;
        to_ts = tmp;
    }

    storage_bucket_t *buckets = (storage_bucket_t *)malloc(max_points * sizeof(storage_bucket_t));
    if (!buckets) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
    }

    size_t count = 0;
    uint32_t bucket_s = 1u;
    storage_err_t qerr = storage_query_range(from_ts, to_ts, max_points, buckets, &count, &bucket_s);
    if (qerr != STORAGE_OK) {
        free(buckets);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "storage query failed");
    }

    /* Stream compact JSON directly via chunked transfer to avoid large heap spikes. */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char hdr[128];
    int hn = snprintf(hdr, sizeof(hdr),
                      "{\"from\":%u,\"to\":%u,\"bucket_s\":%u,\"points\":[",
                      (unsigned)from_ts, (unsigned)to_ts, (unsigned)bucket_s);
    esp_err_t err = httpd_resp_send_chunk(req, hdr, hn);

    char out_buf[1024];
    size_t out_len = 0;

    for (size_t i = 0; i < count && err == ESP_OK; i++) {
        char vmin[16], vmax[16];
        if (buckets[i].vbat_min_mv == VBAT_UNPOPULATED_MV) {
            strcpy(vmin, "null");
            strcpy(vmax, "null");
        } else {
            snprintf(vmin, sizeof(vmin), "%u", (unsigned)buckets[i].vbat_min_mv);
            snprintf(vmax, sizeof(vmax), "%u", (unsigned)buckets[i].vbat_max_mv);
        }

        char row[160];
        int rn = snprintf(row, sizeof(row),
                          "%s[%u,%.2f,%.2f,%.2f,%.2f,%s,%s,%u]",
                          (i == 0 ? "" : ","),
                          (unsigned)buckets[i].last_ts_s,
                          buckets[i].temp_min_x100 / 100.0,
                          buckets[i].temp_max_x100 / 100.0,
                          buckets[i].rh_min_x100 / 100.0,
                          buckets[i].rh_max_x100 / 100.0,
                          vmin, vmax,
                          (unsigned)buckets[i].last_seq_lo);
        if (rn <= 0) {
            continue;
        }
        if (out_len + (size_t)rn > sizeof(out_buf)) {
            err = httpd_resp_send_chunk(req, out_buf, (ssize_t)out_len);
            out_len = 0;
            if (err != ESP_OK) {
                break;
            }
        }
        memcpy(out_buf + out_len, row, (size_t)rn);
        out_len += (size_t)rn;
    }

    if (err == ESP_OK && out_len > 0) {
        err = httpd_resp_send_chunk(req, out_buf, (ssize_t)out_len);
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, "]}", 2);
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }

    free(buckets);
    return err;
}

static int csv_send_cb(const char *buf, size_t len, void *ctx)
{
    httpd_req_t *req = (httpd_req_t *)ctx;
    return (httpd_resp_send_chunk(req, buf, (ssize_t)len) == ESP_OK) ? 0 : -1;
}

static esp_err_t handle_export_csv(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"drybox_history.csv\"");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    storage_err_t err = storage_export_csv(csv_send_cb, req);
    if (err != STORAGE_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t handle_config_post(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len > 512) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body size");
    }

    char body[513];
    int received = 0;
    while (received < req->content_len) {
        int r = httpd_req_recv(req, body + received, (size_t)(req->content_len - received));
        if (r <= 0) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "body read failed");
        }
        received += r;
    }
    body[received] = '\0';

    cJSON *json = cJSON_Parse(body);
    if (!json || !cJSON_IsObject(json)) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid JSON");
    }

    bool has_sleep = false, has_pwr = false, has_stay = false;
    uint32_t sleep_s = 0, stay_s = STAY_AWAKE_DEFAULT_S;
    int32_t tx_pwr = 0;
    bool heater = false, ota_hold = false, reset_stats = false;

    const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, "sleep_interval_s");
    if (item) {
        if (!cJSON_IsNumber(item)) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "sleep_interval_s must be number");
        }
        double v = item->valuedouble;
        if (v < SLEEP_INTERVAL_MIN_S || v > SLEEP_INTERVAL_MAX_S) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "sleep_interval_s out of range (10..86400)");
        }
        has_sleep = true;
        sleep_s = (uint32_t)v;
    }

    item = cJSON_GetObjectItemCaseSensitive(json, "tx_power_qdbm");
    if (item) {
        if (!cJSON_IsNumber(item)) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "tx_power_qdbm must be number");
        }
        double v = item->valuedouble;
        if (v < TX_PWR_QDBM_MIN || v > TX_PWR_QDBM_MAX) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "tx_power_qdbm out of range (8..84)");
        }
        has_pwr = true;
        tx_pwr = (int32_t)v;
    }

    item = cJSON_GetObjectItemCaseSensitive(json, "stay_awake_s");
    if (item) {
        if (!cJSON_IsNumber(item) || item->valuedouble < 0 || item->valuedouble > STAY_AWAKE_MAX_S) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "stay_awake_s out of range (0..255)");
        }
        has_stay = true;
        stay_s = (uint32_t)item->valuedouble;
    }

    item = cJSON_GetObjectItemCaseSensitive(json, "heater_pulse");
    if (cJSON_IsBool(item)) {
        heater = cJSON_IsTrue(item);
    }
    item = cJSON_GetObjectItemCaseSensitive(json, "ota_hold");
    if (cJSON_IsBool(item)) {
        ota_hold = cJSON_IsTrue(item);
    }
    item = cJSON_GetObjectItemCaseSensitive(json, "reset_stats");
    if (cJSON_IsBool(item)) {
        reset_stats = cJSON_IsTrue(item);
    }

    cJSON_Delete(json);

    hub_cfg_t active, pending;
    esp_err_t err = hub_set_pending_cfg(has_sleep, sleep_s,
                                        has_pwr, tx_pwr,
                                        heater, ota_hold,
                                        has_stay, stay_s,
                                        reset_stats,
                                        &active, &pending);
    if (err != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "failed to save config");
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddItemToObject(resp, "active", cfg_to_json(&active, false));
    cJSON_AddItemToObject(resp, "pending", cfg_to_json(&pending, true));
    return send_json_obj(req, resp, "200 OK");
}

esp_err_t httpd_api_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 8;
    cfg.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        return err;
    }

    static const httpd_uri_t uris[] = {
        { .uri = "/",               .method = HTTP_GET,  .handler = handle_index },
        { .uri = "/api/status",     .method = HTTP_GET,  .handler = handle_status },
        { .uri = "/api/history",    .method = HTTP_GET,  .handler = handle_history },
        { .uri = "/api/export.csv", .method = HTTP_GET,  .handler = handle_export_csv },
        { .uri = "/api/config",     .method = HTTP_POST, .handler = handle_config_post },
    };

    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uris[i]));
    }

    ESP_LOGI(TAG, "HTTP server started on port %d", cfg.server_port);
    return ESP_OK;
}
