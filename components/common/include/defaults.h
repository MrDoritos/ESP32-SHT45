#pragma once
#include <stdint.h>

/* Config clamping bounds */
#define SLEEP_INTERVAL_MIN_S        10u
#define SLEEP_INTERVAL_MAX_S        86400u
#define SLEEP_INTERVAL_DEFAULT_S    600u

#define TX_PWR_QDBM_MIN             8
#define TX_PWR_QDBM_MAX             84
#define TX_PWR_QDBM_DEFAULT         34   /* 8.5 dBm */

#define STAY_AWAKE_MAX_S            255u
#define STAY_AWAKE_DEFAULT_S        30u

/* Node A timing & channel recovery */
#define ACK_LISTEN_TIMEOUT_MS       80u
#define CHAN_SCAN_MISS_THRESHOLD    3u
#define NODE_A_DEFAULT_CHANNEL      1u

/* Node B mDNS & SNTP */
#define MDNS_HOSTNAME               "drybox-hub"
#define MDNS_INSTANCE_NAME          "Drybox Sensor Hub"
#define SNTP_SERVER_PRIMARY         "pool.ntp.org"
#define SNTP_SERVER_SECONDARY       "time.nist.gov"
#define VALID_UNIX_TS_MIN           1700000000u  /* ~Nov 2023 */

/* Ring buffer constants */
#define RINGBUF_PARTITION_LABEL     "ringbuf"
#define RINGBUF_PARTITION_SUBTYPE   0x40u
#define RINGBUF_MAGIC               0xD850u
#define RINGBUF_VERSION             1u
#define RINGBUF_SECTOR_SIZE         4096u
#define RINGBUF_SLOTS_PER_SECTOR    255u
#define NTP_BACKLOG_CAPACITY        32u

static inline uint32_t clamp_sleep_interval_s(uint32_t s)
{
    if (s < SLEEP_INTERVAL_MIN_S) {
        return SLEEP_INTERVAL_MIN_S;
    }
    if (s > SLEEP_INTERVAL_MAX_S) {
        return SLEEP_INTERVAL_MAX_S;
    }
    return s;
}

static inline int8_t clamp_tx_power_qdbm(int32_t q)
{
    if (q < TX_PWR_QDBM_MIN) {
        return TX_PWR_QDBM_MIN;
    }
    if (q > TX_PWR_QDBM_MAX) {
        return TX_PWR_QDBM_MAX;
    }
    return (int8_t)q;
}

static inline uint16_t cfg_seq_next(uint16_t cur)
{
    uint16_t next = (uint16_t)(cur + 1u);
    return (next == 0u) ? 1u : next;
}
