#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef ESP_PLATFORM
#include "esp_err.h"
typedef esp_err_t storage_err_t;
#define STORAGE_OK               ESP_OK
#define STORAGE_ERR_INVALID_ARG  ESP_ERR_INVALID_ARG
#define STORAGE_ERR_NO_MEM       ESP_ERR_NO_MEM
#define STORAGE_ERR_NOT_FOUND    ESP_ERR_NOT_FOUND
#define STORAGE_ERR_INVALID_STATE ESP_ERR_INVALID_STATE
#define STORAGE_ERR_FAIL         ESP_FAIL
#else
typedef int storage_err_t;
#define STORAGE_OK               0
#define STORAGE_ERR_INVALID_ARG  (-1)
#define STORAGE_ERR_NO_MEM       (-2)
#define STORAGE_ERR_NOT_FOUND    (-3)
#define STORAGE_ERR_INVALID_STATE (-4)
#define STORAGE_ERR_FAIL         (-5)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Exact sector-aligned on-flash structures (4,096 B = 16 B hdr + 255 * 16 B rec). */
typedef struct {
    uint16_t magic;       /* 0xD850 */
    uint16_t version;     /* 1 */
    uint32_t generation;  /* monotonic sector write counter (starts at 1) */
    uint32_t first_ts_s;  /* Unix epoch of slot 0 */
    uint16_t reserved;
    uint16_t crc16;       /* CRC16-CCITT-FALSE over bytes 0..13 */
} sector_hdr_t;

typedef struct {
    uint32_t ts_s;        /* Unix epoch seconds (valid until 2106) */
    int16_t  temp_c_x100;
    uint16_t rh_x100;
    uint16_t vbat_mv;     /* 0xFFFF if omitted */
    uint16_t seq_lo;      /* low 16 bits of node seq for gap detection */
    int8_t   rssi_dbm;
    uint8_t  flags;       /* low nibble: reset_reason (<= 0x0F), upper: tel flags */
    uint16_t crc16;       /* CRC16-CCITT-FALSE over bytes 0..13 */
} sample_rec_t;

_Static_assert(sizeof(sector_hdr_t) == 16, "sector_hdr_t size mismatch");
_Static_assert(sizeof(sample_rec_t) == 16, "sample_rec_t size mismatch");

typedef struct {
    uint32_t ts_s;        /* bucket start timestamp */
    uint32_t last_ts_s;   /* timestamp of latest sample in bucket */
    int16_t  temp_min_x100;
    int16_t  temp_max_x100;
    uint16_t rh_min_x100;
    uint16_t rh_max_x100;
    uint16_t vbat_min_mv; /* 0xFFFF if no valid vbat in bucket */
    uint16_t vbat_max_mv; /* 0xFFFF if no valid vbat in bucket */
    uint16_t last_seq_lo;
    uint16_t sample_count;
} storage_bucket_t;

typedef struct {
    uint32_t sectors_total;
    uint32_t sectors_used;
    uint32_t records_used;
    uint32_t records_capacity;
    uint32_t corrupt_slots_skipped;
    uint32_t oldest_ts_s;
    uint32_t newest_ts_s;
    uint32_t head_generation;
} storage_stats_t;

/**
 * Callback invoked by storage_export_csv() with formatted CSV chunks
 * (including header row first). Return 0 to continue, non-zero to abort.
 */
typedef int (*storage_csv_cb_t)(const char *buf, size_t len, void *ctx);

storage_err_t storage_init(void);
void          storage_deinit(void);

/* Writes sample_rec_t (crc16 is computed and populated automatically). */
storage_err_t storage_append(const sample_rec_t *rec);

/* Server-side min/max bucket downsampling over [from_ts, to_ts]. */
storage_err_t storage_query_range(uint32_t from_ts,
                                  uint32_t to_ts,
                                  uint32_t max_points,
                                  storage_bucket_t *out_buckets,
                                  size_t *out_count,
                                  uint32_t *out_bucket_s);

/* Streams raw un-decimated CSV oldest-to-newest, locking per sector. */
storage_err_t storage_export_csv(storage_csv_cb_t cb, void *ctx);

storage_err_t storage_stats(storage_stats_t *out_stats);

#ifndef ESP_PLATFORM
/* Host-side mock flash backend for unit testing ringbuf.c directly. */
typedef struct {
    int (*read)(void *ctx, size_t offset, void *dst, size_t size);
    int (*write)(void *ctx, size_t offset, const void *src, size_t size);
    int (*erase)(void *ctx, size_t offset, size_t size);
    size_t size_bytes;
    void *ctx;
} storage_mock_ops_t;

void storage_set_mock_backend(const storage_mock_ops_t *ops);
#endif

#ifdef __cplusplus
}
#endif
