#include "crc16.h"
#include "defaults.h"
#include "protocol.h"
#include "storage.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Simulated NOR flash: writes can only clear bits (1 -> 0); erases set 0xFF. */
typedef struct {
    uint8_t *mem;
    size_t size;
    uint32_t erase_count;
    int fail_erase_at;
    int fail_write_at;
    uint32_t write_count;
    uint32_t read_count;
} mock_flash_t;

static int mock_read(void *ctx, size_t offset, void *dst, size_t size)
{
    mock_flash_t *f = (mock_flash_t *)ctx;
    if (offset + size > f->size) {
        return -1;
    }
    f->read_count++;
    memcpy(dst, f->mem + offset, size);
    return 0;
}

static int mock_write(void *ctx, size_t offset, const void *src, size_t size)
{
    mock_flash_t *f = (mock_flash_t *)ctx;
    if (offset + size > f->size) {
        return -1;
    }
    f->write_count++;
    if (f->fail_write_at > 0 && (int)f->write_count == f->fail_write_at) {
        /* Simulate a torn write corrupting first half only. */
        const uint8_t *s = (const uint8_t *)src;
        size_t half = size / 2;
        for (size_t i = 0; i < half; i++) {
            f->mem[offset + i] &= s[i];
        }
        return -1;
    }
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < size; i++) {
        /* Verify NOR invariant: cannot turn a 0 bit back to 1 without erase. */
        assert((f->mem[offset + i] | s[i]) == f->mem[offset + i]);
        f->mem[offset + i] &= s[i];
    }
    return 0;
}

static int mock_erase(void *ctx, size_t offset, size_t size)
{
    mock_flash_t *f = (mock_flash_t *)ctx;
    if (offset + size > f->size || (offset % RINGBUF_SECTOR_SIZE) != 0 || (size % RINGBUF_SECTOR_SIZE) != 0) {
        return -1;
    }
    f->erase_count++;
    if (f->fail_erase_at > 0 && (int)f->erase_count == f->fail_erase_at) {
        /* Simulate interrupted erase leaving corrupted bytes. */
        memset(f->mem + offset, 0x5A, size);
        return -1;
    }
    memset(f->mem + offset, 0xFF, size);
    return 0;
}

static void init_mock(mock_flash_t *f, size_t num_sectors)
{
    memset(f, 0, sizeof(*f));
    f->size = num_sectors * RINGBUF_SECTOR_SIZE;
    f->mem = (uint8_t *)malloc(f->size);
    assert(f->mem != NULL);
    memset(f->mem, 0xFF, f->size);

    storage_mock_ops_t ops = {
        .read = mock_read,
        .write = mock_write,
        .erase = mock_erase,
        .size_bytes = f->size,
        .ctx = f,
    };
    storage_set_mock_backend(&ops);
}

static void free_mock(mock_flash_t *f)
{
    storage_deinit();
    free(f->mem);
    f->mem = NULL;
}

static sample_rec_t make_rec(uint32_t ts, int16_t temp_x100, uint16_t rh_x100, uint16_t vbat_mv, uint16_t seq)
{
    sample_rec_t r;
    memset(&r, 0, sizeof(r));
    r.ts_s = ts;
    r.temp_c_x100 = temp_x100;
    r.rh_x100 = rh_x100;
    r.vbat_mv = vbat_mv;
    r.seq_lo = seq;
    r.rssi_dbm = -58;
    r.flags = proto_pack_record_flags(TEL_FLAG_DIVIDER_EN, 8);
    return r;
}

typedef struct {
    char *buf;
    size_t len;
    size_t cap;
} csv_acc_t;

static int csv_collect(const char *buf, size_t len, void *ctx)
{
    csv_acc_t *a = (csv_acc_t *)ctx;
    if (a->len + len + 1 > a->cap) {
        size_t new_cap = (a->cap == 0 ? 4096 : a->cap * 2);
        while (new_cap < a->len + len + 1) {
            new_cap *= 2;
        }
        a->buf = (char *)realloc(a->buf, new_cap);
        assert(a->buf != NULL);
        a->cap = new_cap;
    }
    memcpy(a->buf + a->len, buf, len);
    a->len += len;
    a->buf[a->len] = '\0';
    return 0;
}

static size_t count_lines(const char *s)
{
    size_t lines = 0;
    for (; *s; s++) {
        if (*s == '\n') {
            lines++;
        }
    }
    return lines;
}

static void test_crc16_and_protocol(void)
{
    const char *vec = "123456789";
    assert(crc16_ccitt(vec, strlen(vec)) == 0x29B1u);
    assert(crc16_ccitt("", 0) == 0xFFFFu);

    assert(proto_pack_record_flags(TEL_FLAG_DIVIDER_EN | TEL_FLAG_CHAN_SCANNED, 8) == 0x98u);
    assert(proto_pack_record_flags(TEL_FLAG_HEATER_RAN, 16) == 0x2Fu); /* clamped >= 15 */
    assert(cfg_seq_next(0) == 1);
    assert(cfg_seq_next(0xFFFFu) == 1);
    assert(clamp_sleep_interval_s(5) == 10);
    assert(clamp_sleep_interval_s(99999) == 86400);
    assert(clamp_tx_power_qdbm(1) == 8);
    assert(clamp_tx_power_qdbm(100) == 84);
    printf("[PASS] test_crc16_and_protocol\n");
}

static void test_empty_and_single_append(void)
{
    mock_flash_t f;
    init_mock(&f, 4);

    assert(storage_init() == STORAGE_OK);
    storage_stats_t st;
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.sectors_total == 4);
    assert(st.sectors_used == 0);
    assert(st.records_used == 0);
    assert(st.records_capacity == 4 * 255);

    sample_rec_t r = make_rec(1760000000u, 2345, 812, 3980, 1);
    assert(storage_append(&r) == STORAGE_OK);

    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.sectors_used == 1);
    assert(st.records_used == 1);
    assert(st.oldest_ts_s == 1760000000u);
    assert(st.newest_ts_s == 1760000000u);
    assert(st.head_generation == 1);

    /* Reboot / recovery check */
    assert(storage_init() == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 1);
    assert(st.head_generation == 1);

    free_mock(&f);
    printf("[PASS] test_empty_and_single_append\n");
}

static void test_wraparound_and_csv(void)
{
    mock_flash_t f;
    init_mock(&f, 4); /* 4 * 255 = 1020 capacity */
    assert(storage_init() == STORAGE_OK);

    const uint32_t base_ts = 1760000000u;
    const uint32_t total = 1200u; /* forces wrap past sector 0 */
    for (uint32_t i = 0; i < total; i++) {
        uint16_t vbat = (i % 50 == 0) ? VBAT_UNPOPULATED_MV : (uint16_t)(4100 - (i / 10));
        sample_rec_t r = make_rec(base_ts + i * 60u, (int16_t)(2000 + (int)(i % 500)),
                                  (uint16_t)(500 + (i % 400)), vbat, (uint16_t)i);
        assert(storage_append(&r) == STORAGE_OK);
    }

    /* Expected retained: sectors 1,2,3 (255 each = 765) + sector 0 (1200 - 1020 = 180) = 945 */
    storage_stats_t st;
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.sectors_used == 4);
    assert(st.records_used == 945);
    assert(st.head_generation == 5);
    assert(st.oldest_ts_s == base_ts + 255u * 60u);
    assert(st.newest_ts_s == base_ts + (total - 1u) * 60u);

    /* Reboot recovery must preserve exact counts and order */
    assert(storage_init() == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 945);
    assert(st.oldest_ts_s == base_ts + 255u * 60u);
    assert(st.newest_ts_s == base_ts + (total - 1u) * 60u);

    /* Range query with min/max bucketing */
    storage_bucket_t buckets[50];
    size_t count = 0;
    uint32_t bucket_s = 0;
    assert(storage_query_range(st.oldest_ts_s, st.newest_ts_s, 50, buckets, &count, &bucket_s) == STORAGE_OK);
    assert(count > 0 && count <= 50);
    assert(bucket_s > 0);
    for (size_t i = 0; i < count; i++) {
        assert(buckets[i].temp_min_x100 <= buckets[i].temp_max_x100);
        assert(buckets[i].rh_min_x100 <= buckets[i].rh_max_x100);
        assert(buckets[i].sample_count > 0);
        if (i > 0) {
            assert(buckets[i].ts_s > buckets[i - 1].ts_s);
        }
    }

    /* CSV export line count = header + 945 records */
    csv_acc_t acc = {0};
    assert(storage_export_csv(csv_collect, &acc) == STORAGE_OK);
    assert(count_lines(acc.buf) == 946);
    assert(strstr(acc.buf, "timestamp_iso,unix_s,temp_c,rh_pct,vbat_v,seq_lo,rssi_dbm,reset_reason,flags\n") == acc.buf);
    free(acc.buf);

    free_mock(&f);
    printf("[PASS] test_wraparound_and_csv\n");
}

static void test_torn_write_and_erase_recovery(void)
{
    mock_flash_t f;
    init_mock(&f, 4);
    assert(storage_init() == STORAGE_OK);

    const uint32_t base_ts = 1761000000u;
    for (uint32_t i = 0; i < 255; i++) {
        sample_rec_t r = make_rec(base_ts + i * 10u, 2200, 900, 4000, (uint16_t)i);
        assert(storage_append(&r) == STORAGE_OK);
    }
    /* Inject torn write on slot 5 of sector 1 (which is write #258: 1 hdr + 255 + 1 hdr + 1) */
    sample_rec_t r0 = make_rec(base_ts + 2550u, 2210, 901, 3999, 255);
    assert(storage_append(&r0) == STORAGE_OK);

    f.fail_write_at = (int)f.write_count + 1;
    sample_rec_t r_torn = make_rec(base_ts + 2560u, 2220, 902, 3998, 256);
    assert(storage_append(&r_torn) != STORAGE_OK);
    f.fail_write_at = 0;

    /* Simulate reboot: torn slot must be skipped and never overwritten */
    assert(storage_init() == STORAGE_OK);
    storage_stats_t st;
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 256);
    assert(st.corrupt_slots_skipped == 1);

    /* Next append goes cleanly into the slot right after the torn one */
    sample_rec_t r_after = make_rec(base_ts + 2570u, 2230, 903, 3997, 257);
    assert(storage_append(&r_after) == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 257);

    /* Verify interrupted erase on rollover preserves prior sector */
    for (uint32_t i = 0; i < 252; i++) {
        sample_rec_t r = make_rec(base_ts + 2580u + i * 10u, 2240, 904, 3996, (uint16_t)(258 + i));
        assert(storage_append(&r) == STORAGE_OK);
    }
    f.fail_erase_at = (int)f.erase_count + 1;
    sample_rec_t r_roll = make_rec(base_ts + 9999u, 2250, 905, 3995, 600);
    assert(storage_append(&r_roll) != STORAGE_OK);
    f.fail_erase_at = 0;

    assert(storage_init() == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 509);
    assert(st.corrupt_slots_skipped == 1);

    /* Retry append succeeds by erasing the failed sector 2 */
    assert(storage_append(&r_roll) == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 510);
    assert(st.head_generation == 3);

    free_mock(&f);
    printf("[PASS] test_torn_write_and_erase_recovery\n");
}

static void test_garbage_fresh_flash(void)
{
    mock_flash_t f;
    init_mock(&f, 4);
    /* Fill flash with non-FF garbage that lacks valid header magic/CRC */
    memset(f.mem, 0x3C, f.size);

    assert(storage_init() == STORAGE_OK);
    storage_stats_t st;
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 0);
    assert(st.sectors_used == 0);

    sample_rec_t r = make_rec(1762000000u, 1950, 1200, VBAT_UNPOPULATED_MV, 1);
    assert(storage_append(&r) == STORAGE_OK);
    assert(storage_stats(&st) == STORAGE_OK);
    assert(st.records_used == 1);
    assert(st.sectors_used == 1);

    free_mock(&f);
    printf("[PASS] test_garbage_fresh_flash\n");
}

static uint16_t crc16_ref(const void *data, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)bytes[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void test_sector_pruning_and_crc_table(void)
{
    /* Verify lookup-table CRC16 matches bit-by-bit reference across varied lengths/data. */
    uint8_t buf[64];
    for (size_t i = 0; i < sizeof(buf); i++) {
        buf[i] = (uint8_t)(i * 37u + 0x5Au);
    }
    for (size_t len = 0; len <= sizeof(buf); len++) {
        assert(crc16_ccitt(buf, len) == crc16_ref(buf, len));
    }

    /* Populate 8 full sectors with strictly increasing timestamps and verify pruning skips cold sectors. */
    mock_flash_t f;
    init_mock(&f, 8);
    assert(storage_init() == STORAGE_OK);

    const uint32_t base_ts = 1763000000u;
    const uint32_t total = 8u * 255u;
    for (uint32_t i = 0; i < total; i++) {
        sample_rec_t r = make_rec(base_ts + i * 60u, (int16_t)(2100 + (int)(i % 100)), 950, 3950, (uint16_t)i);
        assert(storage_append(&r) == STORAGE_OK);
    }

    /* Query strictly inside sector 3 (slots 765..1019) => should read exactly 1 sector! */
    uint32_t s3_start = base_ts + 800u * 60u;
    uint32_t s3_end = base_ts + 850u * 60u;
    storage_bucket_t buckets[64];
    size_t count = 0;
    uint32_t bucket_s = 0;

    f.read_count = 0;
    assert(storage_query_range(s3_start, s3_end, 64, buckets, &count, &bucket_s) == STORAGE_OK);
    assert(count > 0);
    assert(f.read_count == 1u);

    /* Query completely after newest_ts_s => should read 0 sectors! */
    f.read_count = 0;
    assert(storage_query_range(base_ts + (total + 100u) * 60u, base_ts + (total + 200u) * 60u, 64, buckets, &count, &bucket_s) == STORAGE_OK);
    assert(count == 0);
    assert(f.read_count == 0u);

    /* Re-init from flash and verify Pass 2 rebuilt min/max bounds identically. */
    assert(storage_init() == STORAGE_OK);
    f.read_count = 0;
    assert(storage_query_range(s3_start, s3_end, 64, buckets, &count, &bucket_s) == STORAGE_OK);
    assert(count > 0);
    assert(f.read_count == 1u);

    free_mock(&f);
    printf("[PASS] test_sector_pruning_and_crc_table\n");
}

int main(void)
{
    test_crc16_and_protocol();
    test_empty_and_single_append();
    test_wraparound_and_csv();
    test_torn_write_and_erase_recovery();
    test_garbage_fresh_flash();
    test_sector_pruning_and_crc_table();
    printf("ALL TESTS PASSED\n");
    return 0;
}
