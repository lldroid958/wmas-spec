/*
 * wmas_mesh_host.h - M5 2.4 GHz nRF52840 mesh host coordinator.
 *
 * Implements spec D sec 4, 6, 9.3 and matches tools/sim_m5_mesh_rendezvous.py
 * wire framing, CRC-16-CCITT-FALSE (params/ctrl_plane.yaml), coexistence
 * gating (reference/wmas_ref/coex_gating.py), and split-brain state machine:
 *   - Deterministic Map 0 fallback on missed heartbeats, same-epoch map
 *     conflict, or out-of-window 4-bit epoch divergence (D sec 6).
 *   - STATE_REQ / STATE_RESP rendezvous after total link loss, with Map 0
 *     dwell (100 frames) and post-activation cooldown (100 frames).
 *   - D7 100-frame (50 ms) preload lead enforcement + frame-counter-exact
 *     autonomous hop activation (D sec 4, 8.1).
 *   - mesh_tx_enable coexistence gating with 2-sample setup margin (D sec 9.3).
 *
 * Pure portable C99, zero dynamic allocation, callback-injected UART/SPI + coex.
 */
#ifndef WMAS_MESH_HOST_H
#define WMAS_MESH_HOST_H

#include "wmas_params.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fleet geometry: 10 beltpacks (0..9) + 6 mics (10..15) = 16 endpoints. */
#define WMAS_MESH_MAX_NODES              (WMAS_N_PAIRS_NOMINAL + WMAS_N_MICS)
#define WMAS_MESH_NODE_ALL               0xFFu
#define WMAS_MESH_ALL_NODES_MASK         0xFFFFu

/* Wire message types matching tools/sim_m5_mesh_rendezvous.py */
#define WMAS_MESH_MSG_HOP_ANNOUNCE       0x01u  /* 12 B payload + 2 B CRC = 14 B */
#define WMAS_MESH_MSG_ACK                0x02u  /*  3 B payload + 2 B CRC =  5 B */
#define WMAS_MESH_MSG_STATE_REQ          0x03u  /*  5 B payload + 2 B CRC =  7 B */
#define WMAS_MESH_MSG_STATE_RESP         0x04u  /* 13 B payload + 2 B CRC = 15 B */
#define WMAS_MESH_MSG_KEEPALIVE          0x05u  /*  5 B payload + 2 B CRC =  7 B */
/* ASSUMPTION: 0x06 carries per-mic D4 TPC/TA commands over 2.4 GHz mesh (D sec 7). */
#define WMAS_MESH_MSG_UL_TPC_TA          0x06u  /* 10 B payload + 2 B CRC = 12 B */

#define WMAS_MESH_CRC_BYTES              2u
#define WMAS_MESH_LEN_HOP_ANNOUNCE       14u
#define WMAS_MESH_LEN_ACK                5u
#define WMAS_MESH_LEN_STATE_REQ          7u
#define WMAS_MESH_LEN_STATE_RESP         15u
#define WMAS_MESH_LEN_KEEPALIVE          7u
#define WMAS_MESH_LEN_UL_TPC_TA          12u
#define WMAS_MESH_MAX_FRAME_BYTES        16u

/* ASSUMPTION: fixed-size TX ring buffer capacity (no heap allocation). */
#define WMAS_MESH_TX_QUEUE_CAP           32u

/* ASSUMPTION: timers & ARQ defaults mirrored from sim_m5_mesh_rendezvous.py
 * (D sec 6 specifies fallback behavior, not exact watchdog durations). */
#define WMAS_MESH_DEF_LOSS_TIMEOUT_FR    20u    /* 10 ms at 2000 frames/s */
#define WMAS_MESH_DEF_KEEPALIVE_FR       10u    /*  5 ms at 2000 frames/s */
#define WMAS_MESH_DEF_EPOCH_FWD_WIN      2u     /* max 4-bit forward jump */
#define WMAS_MESH_DEF_MIN_APPLY_LEAD_FR  4u     /* >= 4 frames before target */
#define WMAS_MESH_DEF_PRELOAD_MARGIN_FR  40u    /* release 20 ms ahead of D7 lead */
#define WMAS_MESH_DEF_ARQ_MAX_ATTEMPTS   4u     /* 1 + 3 retries */
#define WMAS_MESH_DEF_BACKOFF_BASE_FR    2u
#define WMAS_MESH_DEF_BACKOFF_CAP_FR     16u
#define WMAS_MESH_DEF_RV_MAX_ATTEMPTS    64u

typedef enum {
    WMAS_MESH_OK               = 0,
    WMAS_MESH_ERR_NULL         = 1,
    WMAS_MESH_ERR_ARG          = 2,
    WMAS_MESH_ERR_CRC          = 3,
    WMAS_MESH_ERR_FRAME        = 4,
    WMAS_MESH_ERR_LEAD_TIME    = 5,
    WMAS_MESH_ERR_QUEUE_FULL   = 6,
    WMAS_MESH_ERR_COEX_BLANKED = 7,
    WMAS_MESH_ERR_STATE        = 8,
    WMAS_MESH_ERR_IO           = 9
} wmas_mesh_status_t;

typedef enum {
    WMAS_COEX_DEV_BELTPACK = 0,
    WMAS_COEX_DEV_MIC      = 1,
    WMAS_COEX_DEV_BASE     = 2
} wmas_coex_device_t;

typedef enum {
    WMAS_MESH_STATE_SYNC          = 0,
    WMAS_MESH_STATE_MAP0_FALLBACK = 1
} wmas_mesh_state_t;

typedef enum {
    WMAS_MESH_CAUSE_NONE          = 0,
    WMAS_MESH_CAUSE_LOSS_TIMEOUT  = 1,
    WMAS_MESH_CAUSE_MAP_CONFLICT  = 2,
    WMAS_MESH_CAUSE_EPOCH_DIVERGE = 3
} wmas_mesh_fallback_cause_t;

typedef enum {
    WMAS_MESH_EVT_MAP0_FALLBACK     = 0,
    WMAS_MESH_EVT_MAP0_EXIT         = 1,
    WMAS_MESH_EVT_RENDEZVOUS_SYNC   = 2,
    WMAS_MESH_EVT_HOP_SCHEDULED     = 3,
    WMAS_MESH_EVT_D7_PRELOAD_READY  = 4,
    WMAS_MESH_EVT_D7_PRELOAD_LATE   = 5,
    WMAS_MESH_EVT_HOP_ACTIVATED     = 6,
    WMAS_MESH_EVT_HOP_DEFERRED      = 7,
    WMAS_MESH_EVT_HOP_MISSED        = 8,
    WMAS_MESH_EVT_RESP_DEFERRED     = 9,
    WMAS_MESH_EVT_ARQ_EXHAUSTED     = 10,
    WMAS_MESH_EVT_CRC_ERROR         = 11
} wmas_mesh_evt_type_t;

typedef struct {
    wmas_mesh_evt_type_t type;
    uint8_t              epoch;
    uint8_t              map_id;
    uint8_t              cause;
    uint32_t             frame_count;
    uint32_t             target_frame;
} wmas_mesh_event_t;

typedef void (*wmas_mesh_event_fn)(void *user, const wmas_mesh_event_t *evt);

/* Dependency-injected UART/SPI radio link + hardware coex pin. */
typedef struct {
    void *user;
    /* Transmit one complete CRC-framed mesh PDU to the nRF52840. Return 0 OK. */
    int (*tx_frame)(void *user, const uint8_t *frame, size_t len,
                    uint32_t frame_count, uint16_t sample_idx);
    /* Optional live PL coexistence pin (lex_mesh_tx_enable_base).
     * When NULL, software mirror wmas_coex_mesh_tx_enable(BASE) governs alone. */
    int (*read_coex_tx_enable)(void *user);
} wmas_mesh_io_t;

typedef struct {
    uint8_t  node_id;
    uint8_t  initial_epoch;
    uint8_t  initial_map_id;
    uint16_t fleet_mask;              /* endpoints expected to ACK hop preload */
    uint32_t loss_timeout_frames;     /* default 20 (10 ms) */
    uint32_t keepalive_frames;        /* default 10 (5 ms) */
    uint32_t map0_dwell_frames;       /* default remap_dwell_frames (100) */
    uint32_t cooldown_frames;         /* default remap_cooldown_frames (100) */
    uint32_t preload_lead_frames;     /* >= d7_mesh_preload_lead_frames (100) */
    uint32_t preload_margin_frames;   /* default 40 (20 ms) */
    uint32_t min_apply_lead_frames;   /* default 4 */
    uint8_t  epoch_forward_window;    /* default 2 */
    uint8_t  arq_max_attempts;        /* default 4 */
    uint8_t  rv_max_attempts;         /* default 64 */
} wmas_mesh_config_t;

typedef struct {
    uint8_t  len;
    uint8_t  data[WMAS_MESH_MAX_FRAME_BYTES];
} wmas_mesh_tx_entry_t;

typedef struct {
    uint8_t  active;
    uint8_t  epoch;
    uint8_t  map_id;
    uint16_t seq;
    uint16_t target_mask;
    uint16_t acked_mask;
    uint32_t release_frame;
    uint32_t target_frame;
    uint32_t next_tx_frame;
    uint8_t  attempts;
    uint8_t  released;
    uint8_t  preload_reported;
} wmas_mesh_pending_hop_t;

typedef struct {
    uint8_t  last_epoch;
    uint8_t  last_map_id;
    uint32_t last_rx_frame;
    uint8_t  seen;
    uint8_t  in_fallback;
} wmas_mesh_node_rec_t;

typedef struct {
    wmas_mesh_config_t      cfg;
    wmas_mesh_io_t          io;
    wmas_mesh_event_fn      on_event;
    void                   *event_user;

    wmas_mesh_state_t       state;
    uint8_t                 epoch;
    uint8_t                 active_map_id;
    uint8_t                 synced_map_id;
    uint16_t                tx_seq;

    uint8_t                 hb_seen;
    uint32_t                last_hb_rx_frame;
    uint8_t                 ka_sent_once;
    uint32_t                last_ka_tx_frame;
    uint8_t                 holdoff_active;
    uint32_t                holdoff_until_frame;
    uint8_t                 cooldown_active;
    uint32_t                cooldown_until_frame;

    uint8_t                 rv_attempts;
    uint8_t                 rv_req_sent;
    uint32_t                next_rv_frame;

    wmas_mesh_pending_hop_t pending;
    wmas_mesh_node_rec_t    nodes[WMAS_MESH_MAX_NODES];

    /* Fixed TX ring buffer drained strictly inside mesh_tx_enable windows */
    wmas_mesh_tx_entry_t    txq[WMAS_MESH_TX_QUEUE_CAP];
    uint8_t                 txq_head;
    uint8_t                 txq_tail;
    uint8_t                 txq_count;

    /* Observability counters */
    uint32_t                stat_tx_frames;
    uint32_t                stat_rx_frames;
    uint32_t                stat_rx_crc_errors;
    uint32_t                stat_rx_malformed;
    uint32_t                stat_coex_deferred;
    uint32_t                stat_queue_drops;
    uint32_t                stat_map0_fallbacks;
    uint32_t                stat_map0_exits;
    uint32_t                stat_rv_syncs;
    uint32_t                stat_rv_resp_deferrals;
    uint32_t                stat_hop_scheduled;
    uint32_t                stat_hop_activated;
    uint32_t                stat_hop_deferred;
    uint32_t                stat_hop_missed;
    uint32_t                stat_d7_preload_ok;
    uint32_t                stat_d7_preload_late;
    uint32_t                stat_arq_retries;
    uint32_t                stat_arq_exhausted;
    uint32_t                stat_announce_ignored_map0;
} wmas_mesh_host_t;

/* Pure CRC-16-CCITT-FALSE helpers (params/ctrl_plane.yaml) */
uint16_t wmas_crc16_ccitt_false(const uint8_t *data, size_t len);
int wmas_crc16_self_check(void);
int wmas_mesh_crc_verify(const uint8_t *frame, size_t len);

/* Exact mirror of reference/wmas_ref/coex_gating.py::mesh_tx_enable */
int wmas_coex_mesh_tx_enable(uint16_t sample_idx, wmas_coex_device_t dev,
                             uint8_t ext_rx);

void wmas_mesh_config_default(wmas_mesh_config_t *cfg);

wmas_mesh_status_t wmas_mesh_init(wmas_mesh_host_t *ctx,
                                  const wmas_mesh_config_t *cfg,
                                  const wmas_mesh_io_t *io,
                                  wmas_mesh_event_fn on_event,
                                  void *event_user);

/* Schedule a hop enforcing D7 >= 100-frame (50 ms) preload lead. */
wmas_mesh_status_t wmas_mesh_schedule_hop(wmas_mesh_host_t *ctx,
                                          uint8_t next_epoch,
                                          uint8_t next_map_id,
                                          uint32_t target_frame,
                                          uint32_t cur_frame);

/* Queue a per-mic D4 UL TPC/TA command for D7 baseline mics (D sec 7). */
wmas_mesh_status_t wmas_mesh_queue_ul_tpc_ta(wmas_mesh_host_t *ctx,
                                             uint8_t mic_idx,
                                             uint8_t tpc_cmd,
                                             uint8_t ta_samples,
                                             uint32_t frame_count);

/* Trigger an explicit STATE_REQ rendezvous frame (e.g. after link restore). */
wmas_mesh_status_t wmas_mesh_request_rendezvous(wmas_mesh_host_t *ctx,
                                                uint32_t frame_count);

/* Process one received CRC-framed PDU (src_node_id < 16 or WMAS_MESH_NODE_ALL). */
wmas_mesh_status_t wmas_mesh_rx_from(wmas_mesh_host_t *ctx,
                                     uint8_t src_node_id,
                                     const uint8_t *frame,
                                     size_t len,
                                     uint32_t frame_count);

wmas_mesh_status_t wmas_mesh_rx(wmas_mesh_host_t *ctx,
                                const uint8_t *frame,
                                size_t len,
                                uint32_t frame_count);

/* Periodic tick: watchdog -> Map 0 fallback, dwell/cooldown, hop activation,
 * keepalive, ARQ retries, and coex-gated TX queue drain. */
void wmas_mesh_tick(wmas_mesh_host_t *ctx,
                    uint32_t frame_count,
                    uint16_t sample_idx,
                    uint32_t now_us);

/* Wire packers (exposed for unit/fault-injection testing). */
size_t wmas_mesh_pack_hop_announce(uint8_t out[WMAS_MESH_LEN_HOP_ANNOUNCE],
                                   uint16_t seq, uint8_t epoch,
                                   uint8_t next_epoch, uint8_t map_id,
                                   uint16_t activation_delta,
                                   uint32_t target_frame);
size_t wmas_mesh_pack_ack(uint8_t out[WMAS_MESH_LEN_ACK], uint16_t seq);
size_t wmas_mesh_pack_state_req(uint8_t out[WMAS_MESH_LEN_STATE_REQ],
                                uint16_t seq, uint8_t node_id,
                                uint8_t last_epoch);
size_t wmas_mesh_pack_state_resp(uint8_t out[WMAS_MESH_LEN_STATE_RESP],
                                 uint8_t epoch, uint8_t active_map,
                                 uint8_t next_epoch, uint8_t next_map,
                                 uint16_t activation_delta,
                                 uint32_t target_frame);
size_t wmas_mesh_pack_keepalive(uint8_t out[WMAS_MESH_LEN_KEEPALIVE],
                                uint8_t epoch, uint8_t active_map,
                                uint16_t seq);

#ifdef __cplusplus
}
#endif
#endif /* WMAS_MESH_HOST_H */
