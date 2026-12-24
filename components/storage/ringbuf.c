#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "storage.h"
#include "crc16.h"
#include "defaults.h"
#include "protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef ESP_PLATFORM
#include "esp_log.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static const char *TAG = "ringbuf";
#define LOG_I(fmt, ...) ESP_LOGI(TAG, fmt, ##__VA_ARGS__)
#define LOG_W(fmt, ...) ESP_LOGW(TAG, fmt, ##__VA_ARGS__)
#define LOG_E(fmt, ...) ESP_LOGE(TAG, fmt, ##__VA_ARGS__)
#else
#define LOG_I(fmt, ...) ((void)0)
#define LOG_W(fmt, ...) ((void)0)
#define LOG_E(fmt, ...) ((void)0)
#endif

typedef struct {
    uint16_t idx;
    uint32_t gen;
} sector_entry_t;

typedef struct {
    bool initialized;
    uint32_t num_sectors;
    uint32_t head_sector;
    uint32_t head_slot;        /* 0..RINGBUF_SLOTS_PER_SECTOR (255 => rollover) */
    uint32_t head_gen;         /* 0 if empty */
    uint32_t next_gen;         /* starts at 1 */
    bool     need_sector_init; /* true if flash has no valid sector yet */
    uint32_t records_used;
    uint32_t sectors_used;
    uint32_t corrupt_slots_skipped;
    uint32_t newest_ts_s;

    /* Per-sector metadata for O(1) stats, pruning & rollover bookkeeping */
    uint8_t  *sector_valid_cnt;
    uint32_t *sector_gen;
    uint32_t *sector_min_ts;
    uint32_t *sector_max_ts;
    bool     *sector_valid;

#ifdef ESP_PLATFORM
    const esp_partition_t *part;
    SemaphoreHandle_t lock;
#else
    storage_mock_ops_t mock;
#endif
} ringbuf_state_t;

static ringbuf_state_t s_rb;

#ifndef ESP_PLATFORM
void storage_set_mock_backend(const storage_mock_ops_t *ops)
{
    if (ops) {
        s_rb.mock = *ops;
    } else {
        memset(&s_rb.mock, 0, sizeof(s_rb.mock));
    }
}
#endif

static inline void rb_lock(void)
{
#ifdef ESP_PLATFORM
    if (s_rb.lock) {
        xSemaphoreTake(s_rb.lock, portMAX_DELAY);
    }
#endif
}

static inline void rb_unlock(void)
{
#ifdef ESP_PLATFORM
    if (s_rb.lock) {
        xSemaphoreGive(s_rb.lock);
    }
#endif
}

static storage_err_t flash_read(size_t offset, void *dst, size_t size)
{
#ifdef ESP_PLATFORM
    return esp_partition_read(s_rb.part, offset, dst, size);
#else
    if (!s_rb.mock.read) {
        return STORAGE_ERR_INVALID_STATE;
    }
    return s_rb.mock.read(s_rb.mock.ctx, offset, dst, size) == 0 ? STORAGE_OK : STORAGE_ERR_FAIL;
#endif
}

static storage_err_t flash_write(size_t offset, const void *src, size_t size)
{
#ifdef ESP_PLATFORM
    return esp_partition_write(s_rb.part, offset, src, size);
#else
    if (!s_rb.mock.write) {
        return STORAGE_ERR_INVALID_STATE;
    }
    return s_rb.mock.write(s_rb.mock.ctx, offset, src, size) == 0 ? STORAGE_OK : STORAGE_ERR_FAIL;
#endif
}

static storage_err_t flash_erase(size_t offset, size_t size)
{
#ifdef ESP_PLATFORM
    return esp_partition_erase_range(s_rb.part, offset, size);
#else
    if (!s_rb.mock.erase) {
        return STORAGE_ERR_INVALID_STATE;
    }
    return s_rb.mock.erase(s_rb.mock.ctx, offset, size) == 0 ? STORAGE_OK : STORAGE_ERR_FAIL;
#endif
}

static bool is_all_ff(const void *buf, size_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    for (size_t i = 0; i < len; i++) {
        if (p[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

static bool sector_hdr_valid(const sector_hdr_t *hdr)
{
    if (hdr->magic != RINGBUF_MAGIC || hdr->version != RINGBUF_VERSION) {
        return false;
    }
    if (hdr->generation == 0u || hdr->generation == 0xFFFFFFFFu) {
        return false;
    }
    uint16_t expected = crc16_ccitt(hdr, 14);
    return hdr->crc16 == expected;
}

static bool sample_rec_valid(const sample_rec_t *rec)
{
    if (is_all_ff(rec, sizeof(*rec))) {
        return false;
    }
    uint16_t expected = crc16_ccitt(rec, 14);
    return rec->crc16 == expected;
}

static int cmp_sector_entry(const void *a, const void *b)
{
    const sector_entry_t *ea = (const sector_entry_t *)a;
    const sector_entry_t *eb = (const sector_entry_t *)b;
    if (ea->gen < eb->gen) {
        return -1;
    }
    if (ea->gen > eb->gen) {
        return 1;
    }
    return 0;
}

/* Builds sorted oldest->newest list of valid sectors. Caller must hold lock. */
static size_t build_sorted_sectors(sector_entry_t *entries)
{
    size_t n = 0;
    for (uint32_t i = 0; i < s_rb.num_sectors; i++) {
        if (s_rb.sector_valid[i]) {
            entries[n].idx = (uint16_t)i;
            entries[n].gen = s_rb.sector_gen[i];
            n++;
        }
    }
    if (n > 1) {
        qsort(entries, n, sizeof(entries[0]), cmp_sector_entry);
    }
    return n;
}

static storage_err_t read_sector(uint32_t sector_idx, uint8_t *buf)
{
    return flash_read((size_t)sector_idx * RINGBUF_SECTOR_SIZE, buf, RINGBUF_SECTOR_SIZE);
}

static void rb_free_tables(void)
{
    free(s_rb.sector_valid_cnt);
    free(s_rb.sector_gen);
    free(s_rb.sector_min_ts);
    free(s_rb.sector_max_ts);
    free(s_rb.sector_valid);
    s_rb.sector_valid_cnt = NULL;
    s_rb.sector_gen = NULL;
    s_rb.sector_min_ts = NULL;
    s_rb.sector_max_ts = NULL;
    s_rb.sector_valid = NULL;
}

void storage_deinit(void)
{
    rb_lock();
    rb_free_tables();
    s_rb.initialized = false;
#ifdef ESP_PLATFORM
    SemaphoreHandle_t lock = s_rb.lock;
    s_rb.lock = NULL;
    s_rb.part = NULL;
    if (lock) {
        xSemaphoreGive(lock);
        vSemaphoreDelete(lock);
    }
#endif
}

storage_err_t storage_init(void)
{
    if (s_rb.initialized) {
        storage_deinit();
    }

    size_t part_size = 0;
#ifdef ESP_PLATFORM
    s_rb.part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                         RINGBUF_PARTITION_SUBTYPE,
                                         RINGBUF_PARTITION_LABEL);
    if (!s_rb.part) {
        LOG_E("partition '%s' (subtype 0x%02x) not found",
              RINGBUF_PARTITION_LABEL, RINGBUF_PARTITION_SUBTYPE);
        return STORAGE_ERR_NOT_FOUND;
    }
    part_size = s_rb.part->size;
    s_rb.lock = xSemaphoreCreateMutex();
    if (!s_rb.lock) {
        return STORAGE_ERR_NO_MEM;
    }
#else
    if (!s_rb.mock.read || !s_rb.mock.write || !s_rb.mock.erase) {
        return STORAGE_ERR_INVALID_STATE;
    }
    part_size = s_rb.mock.size_bytes;
#endif

    uint32_t num_sectors = (uint32_t)(part_size / RINGBUF_SECTOR_SIZE);
    if (num_sectors == 0 || num_sectors > 65535u) {
        storage_deinit();
        return STORAGE_ERR_INVALID_ARG;
    }

    s_rb.num_sectors = num_sectors;
    s_rb.head_sector = 0;
    s_rb.head_slot = 0;
    s_rb.head_gen = 0;
    s_rb.next_gen = 1;
    s_rb.need_sector_init = true;
    s_rb.records_used = 0;
    s_rb.sectors_used = 0;
    s_rb.corrupt_slots_skipped = 0;
    s_rb.newest_ts_s = 0;

    s_rb.sector_valid_cnt = (uint8_t *)calloc(num_sectors, sizeof(uint8_t));
    s_rb.sector_gen = (uint32_t *)calloc(num_sectors, sizeof(uint32_t));
    s_rb.sector_min_ts = (uint32_t *)calloc(num_sectors, sizeof(uint32_t));
    s_rb.sector_max_ts = (uint32_t *)calloc(num_sectors, sizeof(uint32_t));
    s_rb.sector_valid = (bool *)calloc(num_sectors, sizeof(bool));
    uint8_t *sec_buf = (uint8_t *)malloc(RINGBUF_SECTOR_SIZE);
    if (!s_rb.sector_valid_cnt || !s_rb.sector_gen || !s_rb.sector_min_ts
        || !s_rb.sector_max_ts || !s_rb.sector_valid || !sec_buf) {
        free(sec_buf);
        storage_deinit();
        return STORAGE_ERR_NO_MEM;
    }

    bool found_any = false;
    uint32_t best_sector = 0;
    uint32_t best_gen = 0;

    /* Pass 1: read all sector headers to locate valid sectors and write head. */
    for (uint32_t i = 0; i < num_sectors; i++) {
        sector_hdr_t hdr;
        if (flash_read((size_t)i * RINGBUF_SECTOR_SIZE, &hdr, sizeof(hdr)) != STORAGE_OK) {
            continue;
        }
        if (sector_hdr_valid(&hdr)) {
            s_rb.sector_valid[i] = true;
            s_rb.sector_gen[i] = hdr.generation;
            s_rb.sectors_used++;
            if (!found_any || hdr.generation > best_gen) {
                found_any = true;
                best_gen = hdr.generation;
                best_sector = i;
            }
        }
    }

    /* Pass 2: count valid records, corrupt slots, and timestamp bounds per sector. */
    for (uint32_t i = 0; i < num_sectors; i++) {
        if (!s_rb.sector_valid[i]) {
            continue;
        }
        if (read_sector(i, sec_buf) != STORAGE_OK) {
            continue;
        }

        uint8_t valid_cnt = 0;
        uint32_t sec_min_ts = 0;
        uint32_t sec_max_ts = 0;
        uint32_t first_ff_slot = RINGBUF_SLOTS_PER_SECTOR;
        bool seen_ff = false;

        for (uint32_t slot = 0; slot < RINGBUF_SLOTS_PER_SECTOR; slot++) {
            sample_rec_t rec;
            memcpy(&rec, sec_buf + sizeof(sector_hdr_t) + slot * sizeof(sample_rec_t), sizeof(rec));
            if (is_all_ff(&rec, sizeof(rec))) {
                if (!seen_ff) {
                    first_ff_slot = slot;
                    seen_ff = true;
                }
                continue;
            }
            if (sample_rec_valid(&rec)) {
                if (valid_cnt == 0 || rec.ts_s < sec_min_ts) {
                    sec_min_ts = rec.ts_s;
                }
                if (valid_cnt == 0 || rec.ts_s > sec_max_ts) {
                    sec_max_ts = rec.ts_s;
                }
                valid_cnt++;
                if (i == best_sector && rec.ts_s >= s_rb.newest_ts_s) {
                    s_rb.newest_ts_s = rec.ts_s;
                }
            } else {
                s_rb.corrupt_slots_skipped++;
            }
        }

        s_rb.sector_valid_cnt[i] = valid_cnt;
        s_rb.sector_min_ts[i] = sec_min_ts;
        s_rb.sector_max_ts[i] = sec_max_ts;
        s_rb.records_used += valid_cnt;

        if (i == best_sector) {
            s_rb.head_slot = first_ff_slot;
        }
    }

    free(sec_buf);

    if (found_any) {
        s_rb.head_sector = best_sector;
        s_rb.head_gen = best_gen;
        s_rb.next_gen = best_gen + 1u;
        if (s_rb.next_gen == 0u || s_rb.next_gen == 0xFFFFFFFFu) {
            s_rb.next_gen = 1u;
        }
        s_rb.need_sector_init = false;
    }

    s_rb.initialized = true;
    LOG_I("ringbuf ready: %u sectors (%u used), %u records, head=%u:%u gen=%u, corrupt=%u",
          (unsigned)s_rb.num_sectors,
          (unsigned)s_rb.sectors_used,
          (unsigned)s_rb.records_used,
          (unsigned)s_rb.head_sector,
          (unsigned)s_rb.head_slot,
          (unsigned)s_rb.head_gen,
          (unsigned)s_rb.corrupt_slots_skipped);
    return STORAGE_OK;
}

storage_err_t storage_append(const sample_rec_t *rec_in)
{
    if (!rec_in) {
        return STORAGE_ERR_INVALID_ARG;
    }

    sample_rec_t rec = *rec_in;
    rec.crc16 = crc16_ccitt(&rec, 14);

    rb_lock();
    if (!s_rb.initialized) {
        rb_unlock();
        return STORAGE_ERR_INVALID_STATE;
    }

    storage_err_t err = STORAGE_OK;

    if (s_rb.need_sector_init || s_rb.head_slot >= RINGBUF_SLOTS_PER_SECTOR) {
        uint32_t next_sector = s_rb.need_sector_init
                                   ? 0u
                                   : ((s_rb.head_sector + 1u) % s_rb.num_sectors);
        size_t sector_off = (size_t)next_sector * RINGBUF_SECTOR_SIZE;

        err = flash_erase(sector_off, RINGBUF_SECTOR_SIZE);
        if (err != STORAGE_OK) {
            LOG_E("erase failed at sector %u: %d", (unsigned)next_sector, (int)err);
            rb_unlock();
            return err;
        }

        /* Update in-memory bookkeeping for the erased sector. */
        if (s_rb.sector_valid[next_sector]) {
            if (s_rb.records_used >= s_rb.sector_valid_cnt[next_sector]) {
                s_rb.records_used -= s_rb.sector_valid_cnt[next_sector];
            } else {
                s_rb.records_used = 0;
            }
            if (s_rb.sectors_used > 0) {
                s_rb.sectors_used--;
            }
            s_rb.sector_valid[next_sector] = false;
            s_rb.sector_valid_cnt[next_sector] = 0;
            s_rb.sector_gen[next_sector] = 0;
            s_rb.sector_min_ts[next_sector] = 0;
            s_rb.sector_max_ts[next_sector] = 0;
        }

        uint32_t gen = s_rb.next_gen;
        if (gen == 0u || gen == 0xFFFFFFFFu) {
            gen = 1u;
        }

        sector_hdr_t hdr;
        hdr.magic = RINGBUF_MAGIC;
        hdr.version = RINGBUF_VERSION;
        hdr.generation = gen;
        hdr.first_ts_s = rec.ts_s;
        hdr.reserved = 0u;
        hdr.crc16 = crc16_ccitt(&hdr, 14);

        err = flash_write(sector_off, &hdr, sizeof(hdr));
        if (err != STORAGE_OK) {
            LOG_E("hdr write failed at sector %u: %d", (unsigned)next_sector, (int)err);
            rb_unlock();
            return err;
        }

        s_rb.head_sector = next_sector;
        s_rb.head_slot = 0u;
        s_rb.head_gen = gen;
        s_rb.next_gen = gen + 1u;
        if (s_rb.next_gen == 0u || s_rb.next_gen == 0xFFFFFFFFu) {
            s_rb.next_gen = 1u;
        }
        s_rb.need_sector_init = false;
        s_rb.sector_valid[next_sector] = true;
        s_rb.sector_gen[next_sector] = gen;
        s_rb.sector_valid_cnt[next_sector] = 0u;
        s_rb.sector_min_ts[next_sector] = 0u;
        s_rb.sector_max_ts[next_sector] = 0u;
        s_rb.sectors_used++;
    }

    size_t write_off = (size_t)s_rb.head_sector * RINGBUF_SECTOR_SIZE
                     + sizeof(sector_hdr_t)
                     + (size_t)s_rb.head_slot * sizeof(sample_rec_t);

    err = flash_write(write_off, &rec, sizeof(rec));
    if (err == STORAGE_OK) {
        uint8_t prev_cnt = s_rb.sector_valid_cnt[s_rb.head_sector];
        if (prev_cnt == 0u || rec.ts_s < s_rb.sector_min_ts[s_rb.head_sector]) {
            s_rb.sector_min_ts[s_rb.head_sector] = rec.ts_s;
        }
        if (prev_cnt == 0u || rec.ts_s > s_rb.sector_max_ts[s_rb.head_sector]) {
            s_rb.sector_max_ts[s_rb.head_sector] = rec.ts_s;
        }
        s_rb.head_slot++;
        s_rb.sector_valid_cnt[s_rb.head_sector]++;
        s_rb.records_used++;
        if (rec.ts_s >= s_rb.newest_ts_s) {
            s_rb.newest_ts_s = rec.ts_s;
        }
    } else {
        LOG_E("slot write failed at %u:%u: %d",
              (unsigned)s_rb.head_sector, (unsigned)s_rb.head_slot, (int)err);
    }

    rb_unlock();
    return err;
}

storage_err_t storage_query_range(uint32_t from_ts,
                                  uint32_t to_ts,
                                  uint32_t max_points,
                                  storage_bucket_t *out_buckets,
                                  size_t *out_count,
                                  uint32_t *out_bucket_s)
{
    if (!out_buckets || !out_count || max_points == 0 || from_ts > to_ts) {
        return STORAGE_ERR_INVALID_ARG;
    }

    *out_count = 0;

    uint32_t span = (to_ts > from_ts) ? (to_ts - from_ts) : 1u;
    uint32_t bucket_s = (uint32_t)(((uint64_t)span + max_points - 1u) / max_points);
    if (bucket_s == 0u) {
        bucket_s = 1u;
    }
    if (out_bucket_s) {
        *out_bucket_s = bucket_s;
    }

    /* Bucket scratch buffer: allocate once for the query. */
    bool *bucket_used = (bool *)calloc(max_points, sizeof(bool));
    uint8_t *sec_buf = (uint8_t *)malloc(RINGBUF_SECTOR_SIZE);
    if (!bucket_used || !sec_buf) {
        free(bucket_used);
        free(sec_buf);
        return STORAGE_ERR_NO_MEM;
    }

    rb_lock();
    if (!s_rb.initialized) {
        rb_unlock();
        free(bucket_used);
        free(sec_buf);
        return STORAGE_ERR_INVALID_STATE;
    }

    sector_entry_t *entries = (sector_entry_t *)malloc(s_rb.num_sectors * sizeof(sector_entry_t));
    if (!entries) {
        rb_unlock();
        free(bucket_used);
        free(sec_buf);
        return STORAGE_ERR_NO_MEM;
    }

    size_t n_valid = build_sorted_sectors(entries);

    for (size_t i = 0; i < n_valid; i++) {
        uint16_t sidx = entries[i].idx;
        /* Prune sectors whose cached timestamp bounds do not overlap [from_ts, to_ts]. */
        if (s_rb.sector_valid_cnt[sidx] == 0u) {
            continue;
        }
        if (s_rb.sector_max_ts[sidx] < from_ts || s_rb.sector_min_ts[sidx] > to_ts) {
            continue;
        }
        if (read_sector(sidx, sec_buf) != STORAGE_OK) {
            continue;
        }
        for (uint32_t slot = 0; slot < RINGBUF_SLOTS_PER_SECTOR; slot++) {
            sample_rec_t rec;
            memcpy(&rec, sec_buf + sizeof(sector_hdr_t) + slot * sizeof(sample_rec_t), sizeof(rec));
            /* Check range before CRC16 so out-of-range/erased slots skip CRC computation. */
            if (rec.ts_s < from_ts || rec.ts_s > to_ts) {
                continue;
            }
            if (!sample_rec_valid(&rec)) {
                continue;
            }
            uint32_t b = (uint32_t)(((uint64_t)(rec.ts_s - from_ts)) / bucket_s);
            if (b >= max_points) {
                b = max_points - 1u;
            }
            if (!bucket_used[b]) {
                bucket_used[b] = true;
                out_buckets[b].ts_s = from_ts + b * bucket_s;
                out_buckets[b].last_ts_s = rec.ts_s;
                out_buckets[b].temp_min_x100 = rec.temp_c_x100;
                out_buckets[b].temp_max_x100 = rec.temp_c_x100;
                out_buckets[b].rh_min_x100 = rec.rh_x100;
                out_buckets[b].rh_max_x100 = rec.rh_x100;
                out_buckets[b].vbat_min_mv = rec.vbat_mv;
                out_buckets[b].vbat_max_mv = rec.vbat_mv;
                out_buckets[b].last_seq_lo = rec.seq_lo;
                out_buckets[b].sample_count = 1u;
            } else {
                if (rec.temp_c_x100 < out_buckets[b].temp_min_x100) {
                    out_buckets[b].temp_min_x100 = rec.temp_c_x100;
                }
                if (rec.temp_c_x100 > out_buckets[b].temp_max_x100) {
                    out_buckets[b].temp_max_x100 = rec.temp_c_x100;
                }
                if (rec.rh_x100 < out_buckets[b].rh_min_x100) {
                    out_buckets[b].rh_min_x100 = rec.rh_x100;
                }
                if (rec.rh_x100 > out_buckets[b].rh_max_x100) {
                    out_buckets[b].rh_max_x100 = rec.rh_x100;
                }
                if (rec.vbat_mv != VBAT_UNPOPULATED_MV) {
                    if (out_buckets[b].vbat_min_mv == VBAT_UNPOPULATED_MV
                        || rec.vbat_mv < out_buckets[b].vbat_min_mv) {
                        out_buckets[b].vbat_min_mv = rec.vbat_mv;
                    }
                    if (out_buckets[b].vbat_max_mv == VBAT_UNPOPULATED_MV
                        || rec.vbat_mv > out_buckets[b].vbat_max_mv) {
                        out_buckets[b].vbat_max_mv = rec.vbat_mv;
                    }
                }
                if (rec.ts_s >= out_buckets[b].last_ts_s) {
                    out_buckets[b].last_ts_s = rec.ts_s;
                    out_buckets[b].last_seq_lo = rec.seq_lo;
                }
                out_buckets[b].sample_count++;
            }
        }
    }

    free(entries);
    rb_unlock();

    /* Compact occupied buckets in-place. */
    size_t write_idx = 0;
    for (uint32_t b = 0; b < max_points; b++) {
        if (bucket_used[b]) {
            if (write_idx != b) {
                out_buckets[write_idx] = out_buckets[b];
            }
            write_idx++;
        }
    }

    free(bucket_used);
    free(sec_buf);
    *out_count = write_idx;
    return STORAGE_OK;
}

storage_err_t storage_export_csv(storage_csv_cb_t cb, void *ctx)
{
    if (!cb) {
        return STORAGE_ERR_INVALID_ARG;
    }

    const char *header = "timestamp_iso,unix_s,temp_c,rh_pct,vbat_v,seq_lo,rssi_dbm,reset_reason,flags\n";
    if (cb(header, strlen(header), ctx) != 0) {
        return STORAGE_ERR_FAIL;
    }

    uint8_t *sec_buf = (uint8_t *)malloc(RINGBUF_SECTOR_SIZE);
    char *chunk = (char *)malloc(1024);
    if (!sec_buf || !chunk) {
        free(sec_buf);
        free(chunk);
        return STORAGE_ERR_NO_MEM;
    }

    /* Snapshot sorted sector list once under lock. */
    rb_lock();
    if (!s_rb.initialized) {
        rb_unlock();
        free(sec_buf);
        free(chunk);
        return STORAGE_ERR_INVALID_STATE;
    }
    sector_entry_t *entries = (sector_entry_t *)malloc(s_rb.num_sectors * sizeof(sector_entry_t));
    if (!entries) {
        rb_unlock();
        free(sec_buf);
        free(chunk);
        return STORAGE_ERR_NO_MEM;
    }
    size_t n_valid = build_sorted_sectors(entries);
    rb_unlock();

    storage_err_t result = STORAGE_OK;

    for (size_t i = 0; i < n_valid; i++) {
        /* Lock strictly per 4 KB sector read so storage_append stays responsive. */
        rb_lock();
        bool still_valid = s_rb.sector_valid[entries[i].idx]
                           && (s_rb.sector_gen[entries[i].idx] == entries[i].gen);
        storage_err_t rerr = STORAGE_OK;
        if (still_valid) {
            rerr = read_sector(entries[i].idx, sec_buf);
        }
        rb_unlock();

        if (!still_valid || rerr != STORAGE_OK) {
            continue;
        }

        size_t chunk_len = 0;
        for (uint32_t slot = 0; slot < RINGBUF_SLOTS_PER_SECTOR; slot++) {
            sample_rec_t rec;
            memcpy(&rec, sec_buf + sizeof(sector_hdr_t) + slot * sizeof(sample_rec_t), sizeof(rec));
            if (!sample_rec_valid(&rec)) {
                continue;
            }

            time_t t = (time_t)rec.ts_s;
            struct tm utc;
            gmtime_r(&t, &utc);
            char iso[24];
            strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &utc);

            char vbat_str[16];
            if (rec.vbat_mv == VBAT_UNPOPULATED_MV) {
                vbat_str[0] = '\0';
            } else {
                snprintf(vbat_str, sizeof(vbat_str), "%.3f", rec.vbat_mv / 1000.0);
            }

            char line[128];
            int n = snprintf(line, sizeof(line),
                             "%s,%u,%.2f,%.2f,%s,%u,%d,%u,%u\n",
                             iso,
                             (unsigned)rec.ts_s,
                             rec.temp_c_x100 / 100.0,
                             rec.rh_x100 / 100.0,
                             vbat_str,
                             (unsigned)rec.seq_lo,
                             (int)rec.rssi_dbm,
                             (unsigned)(rec.flags & 0x0Fu),
                             (unsigned)((rec.flags >> 4) & 0x0Fu));
            if (n <= 0) {
                continue;
            }
            size_t line_len = (size_t)n;
            if (chunk_len + line_len > 1024u) {
                if (cb(chunk, chunk_len, ctx) != 0) {
                    result = STORAGE_ERR_FAIL;
                    goto done;
                }
                chunk_len = 0;
            }
            memcpy(chunk + chunk_len, line, line_len);
            chunk_len += line_len;
        }

        if (chunk_len > 0) {
            if (cb(chunk, chunk_len, ctx) != 0) {
                result = STORAGE_ERR_FAIL;
                goto done;
            }
        }
    }

done:
    free(entries);
    free(sec_buf);
    free(chunk);
    return result;
}

storage_err_t storage_stats(storage_stats_t *out_stats)
{
    if (!out_stats) {
        return STORAGE_ERR_INVALID_ARG;
    }

    memset(out_stats, 0, sizeof(*out_stats));

    rb_lock();
    if (!s_rb.initialized) {
        rb_unlock();
        return STORAGE_ERR_INVALID_STATE;
    }

    out_stats->sectors_total = s_rb.num_sectors;
    out_stats->sectors_used = s_rb.sectors_used;
    out_stats->records_used = s_rb.records_used;
    out_stats->records_capacity = s_rb.num_sectors * RINGBUF_SLOTS_PER_SECTOR;
    out_stats->corrupt_slots_skipped = s_rb.corrupt_slots_skipped;
    out_stats->newest_ts_s = s_rb.newest_ts_s;
    out_stats->head_generation = s_rb.head_gen;

    /* Find oldest valid timestamp from the lowest-generation valid sector. */
    if (s_rb.sectors_used > 0) {
        bool found = false;
        uint32_t oldest_idx = 0;
        uint32_t oldest_gen = 0;
        for (uint32_t i = 0; i < s_rb.num_sectors; i++) {
            if (!s_rb.sector_valid[i] || s_rb.sector_valid_cnt[i] == 0) {
                continue;
            }
            if (!found || s_rb.sector_gen[i] < oldest_gen) {
                found = true;
                oldest_gen = s_rb.sector_gen[i];
                oldest_idx = i;
            }
        }
        if (found) {
            size_t base = (size_t)oldest_idx * RINGBUF_SECTOR_SIZE + sizeof(sector_hdr_t);
            for (uint32_t slot = 0; slot < RINGBUF_SLOTS_PER_SECTOR; slot++) {
                sample_rec_t rec;
                if (flash_read(base + slot * sizeof(sample_rec_t), &rec, sizeof(rec)) != STORAGE_OK) {
                    break;
                }
                if (sample_rec_valid(&rec)) {
                    out_stats->oldest_ts_s = rec.ts_s;
                    break;
                }
            }
        }
    }

    rb_unlock();
    return STORAGE_OK;
}
