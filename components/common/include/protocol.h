#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_VER             1
#define VBAT_UNPOPULATED_MV   0xFFFFu

/* telemetry_pkt_t.flags */
#define TEL_FLAG_DIVIDER_EN   (1u << 0)
#define TEL_FLAG_HEATER_RAN   (1u << 1)
#define TEL_FLAG_BROWNOUT_RST (1u << 2)
#define TEL_FLAG_CHAN_SCANNED (1u << 3)

/* ack_cfg_pkt_t.flags */
#define CFG_FLAG_HEATER_PULSE (1u << 0)
#define CFG_FLAG_OTA_HOLD     (1u << 1)
#define CFG_FLAG_RESET_STATS  (1u << 2)

/* Note: telemetry_pkt_t uses tx_pwr_qdbm; ack_cfg_pkt_t uses tx_power_qdbm. */
typedef struct {
    uint8_t  ver;
    uint8_t  node_id;
    uint8_t  reset_reason;    /* esp_reset_reason_t */
    uint8_t  flags;
    uint32_t seq;             /* monotonic, RTC_DATA_ATTR */
    int16_t  temp_c_x100;     /* e.g. 2345 = 23.45 C */
    uint16_t rh_x100;         /* e.g.  812 =  8.12 %RH */
    uint16_t vbat_mv;         /* 0xFFFF if ADC disabled */
    uint16_t cfg_seq_ack;     /* last applied ack cfg_seq */
    uint32_t node_uptime_s;   /* RTC-accumulated battery runtime */
    uint32_t wake_count;      /* RTC wake counter */
    int8_t   tx_pwr_qdbm;     /* 0.25 dBm steps; 34 = 8.5 dBm */
    uint8_t  reserved;
    uint16_t prev_awake_ms;   /* active duration of prior wake (clamped <= 65535) */
} telemetry_pkt_t;

typedef struct {
    uint8_t  ver;
    uint8_t  flags;
    uint16_t cfg_seq;         /* increments on every UI config change (skips 0) */
    uint32_t sleep_interval_s;/* clamped 10..86400 s */
    int8_t   tx_power_qdbm;   /* clamped 8..84 (2..21 dBm max per HW) */
    uint8_t  stay_awake_s;    /* used only when CFG_FLAG_OTA_HOLD set */
    uint16_t reserved;
} ack_cfg_pkt_t;

_Static_assert(sizeof(telemetry_pkt_t) == 28, "telemetry_pkt_t size mismatch");
_Static_assert(sizeof(ack_cfg_pkt_t)   == 12, "ack_cfg_pkt_t size mismatch");

static inline uint8_t proto_pack_record_flags(uint8_t tel_flags, uint8_t reset_reason)
{
    uint8_t rr = (reset_reason <= 0x0Eu) ? reset_reason : 0x0Fu;
    return (uint8_t)(((tel_flags & 0x0Fu) << 4) | (rr & 0x0Fu));
}

#ifdef __cplusplus
}
#endif
