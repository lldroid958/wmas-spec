/*
 * wmas_mesh_host.c - M5 2.4 GHz nRF52840 mesh host coordinator.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 */
#include "wmas_mesh_host.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* Big-endian helpers & CRC-16-CCITT-FALSE (params/ctrl_plane.yaml)    */
/* ------------------------------------------------------------------ */
static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFu);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFu);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

uint16_t wmas_crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = WMAS_CTRL_CRC_INIT;
    size_t i;
    unsigned b;

    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0u; b < 8u; b++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ WMAS_CTRL_CRC_POLY);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return (uint16_t)(crc ^ WMAS_CTRL_CRC_XOROUT);
}

int wmas_crc16_self_check(void)
{
    static const uint8_t check_vec[9] = {
        '1', '2', '3', '4', '5', '6', '7', '8', '9'
    };
    return wmas_crc16_ccitt_false(check_vec, sizeof(check_vec)) ==
           WMAS_CTRL_CRC_CHECK;
}

int wmas_mesh_crc_verify(const uint8_t *frame, size_t len)
{
    uint16_t rx_crc;
    uint16_t calc_crc;

    if (frame == NULL || len < WMAS_MESH_CRC_BYTES) {
        return 0;
    }
    rx_crc = get_be16(&frame[len - WMAS_MESH_CRC_BYTES]);
    calc_crc = wmas_crc16_ccitt_false(frame, len - WMAS_MESH_CRC_BYTES);
    return (rx_crc == calc_crc) ? 1 : 0;
}

static size_t append_crc(uint8_t *buf, size_t payload_len)
{
    uint16_t crc = wmas_crc16_ccitt_false(buf, payload_len);
    put_be16(&buf[payload_len], crc);
    return payload_len + WMAS_MESH_CRC_BYTES;
}

/* ------------------------------------------------------------------ */
/* Wire packers matching tools/sim_m5_mesh_rendezvous.py               */
/* ------------------------------------------------------------------ */
size_t wmas_mesh_pack_hop_announce(uint8_t out[WMAS_MESH_LEN_HOP_ANNOUNCE],
                                   uint16_t seq, uint8_t epoch,
                                   uint8_t next_epoch, uint8_t map_id,
                                   uint16_t activation_delta,
                                   uint32_t target_frame)
{
    out[0] = WMAS_MESH_MSG_HOP_ANNOUNCE;
    out[1] = epoch & WMAS_CTRL_EPOCH_MASK;
    out[2] = next_epoch & WMAS_CTRL_EPOCH_MASK;
    out[3] = map_id & WMAS_CTRL_MAP_ID_MASK;
    put_be16(&out[4], seq);
    put_be16(&out[6], activation_delta);
    put_be32(&out[8], target_frame & WMAS_FRAME_COUNTER_MASK);
    return append_crc(out, 12u);
}

size_t wmas_mesh_pack_ack(uint8_t out[WMAS_MESH_LEN_ACK], uint16_t seq)
{
    out[0] = WMAS_MESH_MSG_ACK;
    put_be16(&out[1], seq);
    return append_crc(out, 3u);
}

size_t wmas_mesh_pack_state_req(uint8_t out[WMAS_MESH_LEN_STATE_REQ],
                                uint16_t seq, uint8_t node_id,
                                uint8_t last_epoch)
{
    out[0] = WMAS_MESH_MSG_STATE_REQ;
    put_be16(&out[1], seq);
    out[3] = node_id;
    out[4] = last_epoch & WMAS_CTRL_EPOCH_MASK;
    return append_crc(out, 5u);
}

size_t wmas_mesh_pack_state_resp(uint8_t out[WMAS_MESH_LEN_STATE_RESP],
                                 uint8_t epoch, uint8_t active_map,
                                 uint8_t next_epoch, uint8_t next_map,
                                 uint16_t activation_delta,
                                 uint32_t target_frame)
{
    out[0] = WMAS_MESH_MSG_STATE_RESP;
    out[1] = epoch & WMAS_CTRL_EPOCH_MASK;
    out[2] = active_map & WMAS_CTRL_MAP_ID_MASK;
    out[3] = next_epoch & WMAS_CTRL_EPOCH_MASK;
    out[4] = next_map & WMAS_CTRL_MAP_ID_MASK;
    put_be16(&out[5], activation_delta);
    put_be16(&out[7], 0u);
    put_be32(&out[9], target_frame & WMAS_FRAME_COUNTER_MASK);
    return append_crc(out, 13u);
}

size_t wmas_mesh_pack_keepalive(uint8_t out[WMAS_MESH_LEN_KEEPALIVE],
                                uint8_t epoch, uint8_t active_map,
                                uint16_t seq)
{
    out[0] = WMAS_MESH_MSG_KEEPALIVE;
    out[1] = epoch & WMAS_CTRL_EPOCH_MASK;
    out[2] = active_map & WMAS_CTRL_MAP_ID_MASK;
    put_be16(&out[3], seq);
    return append_crc(out, 5u);
}

static size_t pack_ul_tpc_ta(uint8_t out[WMAS_MESH_LEN_UL_TPC_TA],
                             uint8_t mic_idx, uint8_t tpc_cmd,
                             uint8_t ta_samples, uint16_t seq,
                             uint32_t frame_count)
{
    out[0] = WMAS_MESH_MSG_UL_TPC_TA;
    out[1] = mic_idx;
    out[2] = tpc_cmd & 0x03u;
    out[3] = ta_samples & 0x07u;
    put_be16(&out[4], seq);
    put_be32(&out[6], frame_count & WMAS_FRAME_COUNTER_MASK);
    return append_crc(out, 10u);
}

/* ------------------------------------------------------------------ */
/* Coexistence gating mirror (coex_gating.py / tdd_timing_gen.sv)      */
/* ------------------------------------------------------------------ */
static int probe_in_window(uint16_t p, uint16_t lo, uint16_t hi)
{
    return (p >= lo && p <= hi) ? 1 : 0;
}

int wmas_coex_mesh_tx_enable(uint16_t sample_idx, wmas_coex_device_t dev,
                             uint8_t ext_rx)
{
    uint16_t lo;
    uint16_t hi;
    uint16_t offset;

    if (sample_idx >= WMAS_SUPERFRAME_SAMPLES) {
        return 0;
    }
    if (dev == WMAS_COEX_DEV_BASE) {
        lo = WMAS_UL_SYNC_START_SAMPLE;
        hi = WMAS_UL_DATA_END_SAMPLE;
    } else if (dev == WMAS_COEX_DEV_MIC && ext_rx == 0u) {
        lo = WMAS_DL_SYNC_START_SAMPLE;
        hi = WMAS_DL_SYNC_END_SAMPLE;
    } else {
        /* Beltpack or mic extended_rx (D7 51.75% alternative) */
        lo = WMAS_DL_SYNC_START_SAMPLE;
        hi = WMAS_DL_DATA_END_SAMPLE;
    }

    for (offset = 0u; offset <= WMAS_COEX_SETUP_SAMPLES; offset++) {
        uint16_t probe = (uint16_t)((sample_idx + offset) %
                                    WMAS_SUPERFRAME_SAMPLES);
        if (probe_in_window(probe, lo, hi) != 0) {
            return 0;
        }
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* Internal helpers                                                    */
/* ------------------------------------------------------------------ */
static void emit_evt(wmas_mesh_host_t *ctx, wmas_mesh_evt_type_t type,
                     uint8_t epoch, uint8_t map_id, uint8_t cause,
                     uint32_t frame_count, uint32_t target_frame)
{
    if (ctx->on_event != NULL) {
        wmas_mesh_event_t evt;
        evt.type = type;
        evt.epoch = epoch & WMAS_CTRL_EPOCH_MASK;
        evt.map_id = map_id & WMAS_CTRL_MAP_ID_MASK;
        evt.cause = cause;
        evt.frame_count = frame_count & WMAS_FRAME_COUNTER_MASK;
        evt.target_frame = target_frame & WMAS_FRAME_COUNTER_MASK;
        ctx->on_event(ctx->event_user, &evt);
    }
}

static wmas_mesh_status_t txq_push(wmas_mesh_host_t *ctx,
                                   const uint8_t *frame, size_t len)
{
    if (len == 0u || len > WMAS_MESH_MAX_FRAME_BYTES) {
        return WMAS_MESH_ERR_ARG;
    }
    if (ctx->txq_count >= WMAS_MESH_TX_QUEUE_CAP) {
        ctx->stat_queue_drops++;
        return WMAS_MESH_ERR_QUEUE_FULL;
    }
    ctx->txq[ctx->txq_head].len = (uint8_t)len;
    memcpy(ctx->txq[ctx->txq_head].data, frame, len);
    ctx->txq_head = (uint8_t)((ctx->txq_head + 1u) % WMAS_MESH_TX_QUEUE_CAP);
    ctx->txq_count++;
    return WMAS_MESH_OK;
}

static int base_tx_permitted(const wmas_mesh_host_t *ctx, uint16_t sample_idx)
{
    if (wmas_coex_mesh_tx_enable(sample_idx, WMAS_COEX_DEV_BASE, 0u) == 0) {
        return 0;
    }
    if (ctx->io.read_coex_tx_enable != NULL &&
        ctx->io.read_coex_tx_enable(ctx->io.user) == 0) {
        return 0;
    }
    return 1;
}

static void txq_drain_one(wmas_mesh_host_t *ctx, uint32_t frame_count,
                          uint16_t sample_idx)
{
    const wmas_mesh_tx_entry_t *e;

    if (ctx->txq_count == 0u) {
        return;
    }
    if (base_tx_permitted(ctx, sample_idx) == 0) {
        ctx->stat_coex_deferred++;
        return;
    }
    e = &ctx->txq[ctx->txq_tail];
    if (ctx->io.tx_frame(ctx->io.user, e->data, e->len,
                         frame_count & WMAS_FRAME_COUNTER_MASK,
                         sample_idx) == 0) {
        ctx->txq_tail = (uint8_t)((ctx->txq_tail + 1u) % WMAS_MESH_TX_QUEUE_CAP);
        ctx->txq_count--;
        ctx->stat_tx_frames++;
    }
}

static void enter_map0_fallback(wmas_mesh_host_t *ctx, uint32_t frame_count,
                                wmas_mesh_fallback_cause_t cause)
{
    uint32_t f24 = frame_count & WMAS_FRAME_COUNTER_MASK;

    if (ctx->state == WMAS_MESH_STATE_MAP0_FALLBACK) {
        return;
    }
    ctx->state = WMAS_MESH_STATE_MAP0_FALLBACK;
    ctx->active_map_id = WMAS_CTRL_DEFAULT_MAP_ID;
    ctx->synced_map_id = WMAS_CTRL_DEFAULT_MAP_ID;
    memset(&ctx->pending, 0, sizeof(ctx->pending));
    ctx->holdoff_active = 1u;
    ctx->holdoff_until_frame = wmas_frame24_add(f24, ctx->cfg.map0_dwell_frames);
    ctx->rv_attempts = 0u;
    ctx->rv_req_sent = 0u;
    ctx->next_rv_frame = wmas_frame24_add(f24, 1u);
    ctx->stat_map0_fallbacks++;
    emit_evt(ctx, WMAS_MESH_EVT_MAP0_FALLBACK, ctx->epoch,
             WMAS_CTRL_DEFAULT_MAP_ID, (uint8_t)cause, f24, 0u);
}

static uint32_t arq_backoff_frames(uint8_t attempt)
{
    uint32_t b = (uint32_t)WMAS_MESH_DEF_BACKOFF_BASE_FR + (uint32_t)attempt;
    if (b > WMAS_MESH_DEF_BACKOFF_CAP_FR) {
        b = WMAS_MESH_DEF_BACKOFF_CAP_FR;
    }
    return b;
}

static void queue_hop_announce(wmas_mesh_host_t *ctx, uint32_t frame_count)
{
    uint8_t buf[WMAS_MESH_LEN_HOP_ANNOUNCE];
    int32_t rem = wmas_frame24_diff(ctx->pending.target_frame, frame_count);
    uint16_t delta;
    size_t len;

    if (rem < 0) {
        delta = 0u;
    } else if (rem > (int32_t)WMAS_CTRL_ACT_DELTA_MAX) {
        delta = WMAS_CTRL_ACT_DELTA_MAX;
    } else {
        delta = (uint16_t)rem;
    }
    len = wmas_mesh_pack_hop_announce(buf, ctx->pending.seq, ctx->epoch,
                                      ctx->pending.epoch, ctx->pending.map_id,
                                      delta, ctx->pending.target_frame);
    if (txq_push(ctx, buf, len) == WMAS_MESH_OK) {
        ctx->pending.attempts++;
        ctx->pending.released = 1u;
        ctx->pending.next_tx_frame = wmas_frame24_add(
            frame_count, arq_backoff_frames(ctx->pending.attempts));
    }
}

static void queue_state_resp(wmas_mesh_host_t *ctx, uint32_t frame_count)
{
    uint8_t buf[WMAS_MESH_LEN_STATE_RESP];
    uint8_t next_ep = ctx->epoch;
    uint8_t next_map = ctx->active_map_id;
    uint32_t tgt = frame_count & WMAS_FRAME_COUNTER_MASK;
    uint16_t delta = 0u;
    size_t len;

    if (ctx->pending.active != 0u) {
        int32_t rem = wmas_frame24_diff(ctx->pending.target_frame, frame_count);
        next_ep = ctx->pending.epoch;
        next_map = ctx->pending.map_id;
        tgt = ctx->pending.target_frame;
        if (rem > 0) {
            delta = (rem > (int32_t)WMAS_CTRL_ACT_DELTA_MAX)
                        ? WMAS_CTRL_ACT_DELTA_MAX
                        : (uint16_t)rem;
        }
    }
    len = wmas_mesh_pack_state_resp(buf, ctx->epoch, ctx->active_map_id,
                                    next_ep, next_map, delta, tgt);
    (void)txq_push(ctx, buf, len);
}

static void handle_ack(wmas_mesh_host_t *ctx, uint8_t src_node_id,
                       uint16_t seq, uint32_t frame_count)
{
    int32_t lead;

    if (ctx->pending.active == 0u || seq != ctx->pending.seq) {
        return;
    }
    if (src_node_id == WMAS_MESH_NODE_ALL) {
        ctx->pending.acked_mask = ctx->pending.target_mask;
    } else if (src_node_id < WMAS_MESH_MAX_NODES) {
        ctx->pending.acked_mask |= (uint16_t)(1u << src_node_id);
        ctx->nodes[src_node_id].last_rx_frame = frame_count;
        ctx->nodes[src_node_id].seen = 1u;
    }
    if (ctx->pending.preload_reported == 0u &&
        (ctx->pending.acked_mask & ctx->pending.target_mask) ==
            ctx->pending.target_mask) {
        ctx->pending.preload_reported = 1u;
        lead = wmas_frame24_diff(ctx->pending.target_frame, frame_count);
        if (lead >= (int32_t)ctx->cfg.preload_lead_frames) {
            ctx->stat_d7_preload_ok++;
            emit_evt(ctx, WMAS_MESH_EVT_D7_PRELOAD_READY, ctx->pending.epoch,
                     ctx->pending.map_id, 0u, frame_count,
                     ctx->pending.target_frame);
        } else {
            ctx->stat_d7_preload_late++;
            emit_evt(ctx, WMAS_MESH_EVT_D7_PRELOAD_LATE, ctx->pending.epoch,
                     ctx->pending.map_id, 0u, frame_count,
                     ctx->pending.target_frame);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
void wmas_mesh_config_default(wmas_mesh_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->node_id = 0u;
    cfg->initial_epoch = 0u;
    cfg->initial_map_id = WMAS_CTRL_DEFAULT_MAP_ID;
    cfg->fleet_mask = WMAS_MESH_ALL_NODES_MASK;
    cfg->loss_timeout_frames = WMAS_MESH_DEF_LOSS_TIMEOUT_FR;
    cfg->keepalive_frames = WMAS_MESH_DEF_KEEPALIVE_FR;
    cfg->map0_dwell_frames = WMAS_REMAP_DWELL_FRAMES;
    cfg->cooldown_frames = WMAS_REMAP_COOLDOWN_FRAMES;
    cfg->preload_lead_frames = WMAS_D7_PRELOAD_LEAD_FRAMES;
    cfg->preload_margin_frames = WMAS_MESH_DEF_PRELOAD_MARGIN_FR;
    cfg->min_apply_lead_frames = WMAS_MESH_DEF_MIN_APPLY_LEAD_FR;
    cfg->epoch_forward_window = WMAS_MESH_DEF_EPOCH_FWD_WIN;
    cfg->arq_max_attempts = WMAS_MESH_DEF_ARQ_MAX_ATTEMPTS;
    cfg->rv_max_attempts = WMAS_MESH_DEF_RV_MAX_ATTEMPTS;
}

wmas_mesh_status_t wmas_mesh_init(wmas_mesh_host_t *ctx,
                                  const wmas_mesh_config_t *cfg,
                                  const wmas_mesh_io_t *io,
                                  wmas_mesh_event_fn on_event,
                                  void *event_user)
{
    wmas_mesh_config_t eff;

    if (ctx == NULL || io == NULL || io->tx_frame == NULL) {
        return WMAS_MESH_ERR_NULL;
    }
    if (cfg != NULL) {
        eff = *cfg;
    } else {
        wmas_mesh_config_default(&eff);
    }
    if (eff.loss_timeout_frames == 0u) {
        eff.loss_timeout_frames = WMAS_MESH_DEF_LOSS_TIMEOUT_FR;
    }
    if (eff.keepalive_frames == 0u) {
        eff.keepalive_frames = WMAS_MESH_DEF_KEEPALIVE_FR;
    }
    if (eff.preload_lead_frames < WMAS_D7_PRELOAD_LEAD_FRAMES) {
        eff.preload_lead_frames = WMAS_D7_PRELOAD_LEAD_FRAMES;
    }
    if (eff.min_apply_lead_frames == 0u) {
        eff.min_apply_lead_frames = WMAS_MESH_DEF_MIN_APPLY_LEAD_FR;
    }
    if (eff.epoch_forward_window == 0u ||
        eff.epoch_forward_window >= WMAS_CTRL_EPOCH_MOD) {
        eff.epoch_forward_window = WMAS_MESH_DEF_EPOCH_FWD_WIN;
    }
    if (eff.arq_max_attempts == 0u) {
        eff.arq_max_attempts = WMAS_MESH_DEF_ARQ_MAX_ATTEMPTS;
    }
    if (eff.rv_max_attempts == 0u) {
        eff.rv_max_attempts = WMAS_MESH_DEF_RV_MAX_ATTEMPTS;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = eff;
    ctx->io = *io;
    ctx->on_event = on_event;
    ctx->event_user = event_user;
    ctx->state = WMAS_MESH_STATE_SYNC;
    ctx->epoch = eff.initial_epoch & WMAS_CTRL_EPOCH_MASK;
    ctx->active_map_id = eff.initial_map_id & WMAS_CTRL_MAP_ID_MASK;
    ctx->synced_map_id = ctx->active_map_id;
    return WMAS_MESH_OK;
}

wmas_mesh_status_t wmas_mesh_schedule_hop(wmas_mesh_host_t *ctx,
                                          uint8_t next_epoch,
                                          uint8_t next_map_id,
                                          uint32_t target_frame,
                                          uint32_t cur_frame)
{
    uint32_t f_cur;
    uint32_t f_tgt;
    int32_t lead;
    int32_t total_offset;

    if (ctx == NULL) {
        return WMAS_MESH_ERR_NULL;
    }
    if (ctx->state != WMAS_MESH_STATE_SYNC) {
        return WMAS_MESH_ERR_STATE;
    }
    f_cur = cur_frame & WMAS_FRAME_COUNTER_MASK;
    f_tgt = target_frame & WMAS_FRAME_COUNTER_MASK;
    lead = wmas_frame24_diff(f_tgt, f_cur);
    if (lead < (int32_t)ctx->cfg.preload_lead_frames) {
        return WMAS_MESH_ERR_LEAD_TIME;
    }
    if (lead > (int32_t)WMAS_CTRL_ACT_DELTA_MAX) {
        return WMAS_MESH_ERR_ARG;
    }

    memset(&ctx->pending, 0, sizeof(ctx->pending));
    ctx->pending.active = 1u;
    ctx->pending.epoch = next_epoch & WMAS_CTRL_EPOCH_MASK;
    ctx->pending.map_id = next_map_id & WMAS_CTRL_MAP_ID_MASK;
    ctx->pending.seq = ++ctx->tx_seq;
    ctx->pending.target_mask = ctx->cfg.fleet_mask;
    ctx->pending.target_frame = f_tgt;

    total_offset = (int32_t)(ctx->cfg.preload_lead_frames +
                             ctx->cfg.preload_margin_frames);
    if (lead > total_offset) {
        ctx->pending.release_frame =
            wmas_frame24_add(f_tgt, (uint32_t)(WMAS_FRAME_COUNTER_MASK + 1u -
                                               (uint32_t)total_offset));
    } else {
        ctx->pending.release_frame = f_cur;
    }
    ctx->pending.next_tx_frame = ctx->pending.release_frame;
    ctx->stat_hop_scheduled++;
    emit_evt(ctx, WMAS_MESH_EVT_HOP_SCHEDULED, ctx->pending.epoch,
             ctx->pending.map_id, 0u, f_cur, f_tgt);
    return WMAS_MESH_OK;
}

wmas_mesh_status_t wmas_mesh_queue_ul_tpc_ta(wmas_mesh_host_t *ctx,
                                             uint8_t mic_idx,
                                             uint8_t tpc_cmd,
                                             uint8_t ta_samples,
                                             uint32_t frame_count)
{
    uint8_t buf[WMAS_MESH_LEN_UL_TPC_TA];
    size_t len;

    if (ctx == NULL) {
        return WMAS_MESH_ERR_NULL;
    }
    if (mic_idx >= WMAS_N_MICS || tpc_cmd == 2u ||
        ta_samples > WMAS_TA_MAX_SAMPLES) {
        return WMAS_MESH_ERR_ARG;
    }
    len = pack_ul_tpc_ta(buf, mic_idx, tpc_cmd, ta_samples, ++ctx->tx_seq,
                         frame_count);
    return txq_push(ctx, buf, len);
}

wmas_mesh_status_t wmas_mesh_request_rendezvous(wmas_mesh_host_t *ctx,
                                                uint32_t frame_count)
{
    uint8_t buf[WMAS_MESH_LEN_STATE_REQ];
    size_t len;

    if (ctx == NULL) {
        return WMAS_MESH_ERR_NULL;
    }
    if (ctx->rv_attempts >= ctx->cfg.rv_max_attempts) {
        return WMAS_MESH_ERR_STATE;
    }
    len = wmas_mesh_pack_state_req(buf, ++ctx->tx_seq, ctx->cfg.node_id,
                                   ctx->epoch);
    if (txq_push(ctx, buf, len) != WMAS_MESH_OK) {
        return WMAS_MESH_ERR_QUEUE_FULL;
    }
    ctx->rv_attempts++;
    ctx->rv_req_sent = 1u;
    ctx->next_rv_frame =
        wmas_frame24_add(frame_count & WMAS_FRAME_COUNTER_MASK,
                         arq_backoff_frames(ctx->rv_attempts));
    return WMAS_MESH_OK;
}

wmas_mesh_status_t wmas_mesh_rx_from(wmas_mesh_host_t *ctx,
                                     uint8_t src_node_id,
                                     const uint8_t *frame,
                                     size_t len,
                                     uint32_t frame_count)
{
    uint32_t f24 = frame_count & WMAS_FRAME_COUNTER_MASK;
    uint8_t msg_type;

    if (ctx == NULL || frame == NULL) {
        return WMAS_MESH_ERR_NULL;
    }
    if (len < (1u + WMAS_MESH_CRC_BYTES)) {
        ctx->stat_rx_malformed++;
        return WMAS_MESH_ERR_FRAME;
    }
    if (wmas_mesh_crc_verify(frame, len) == 0) {
        ctx->stat_rx_crc_errors++;
        emit_evt(ctx, WMAS_MESH_EVT_CRC_ERROR, ctx->epoch, ctx->active_map_id,
                 0u, f24, 0u);
        return WMAS_MESH_ERR_CRC;
    }

    ctx->stat_rx_frames++;
    msg_type = frame[0];

    switch (msg_type) {
    case WMAS_MESH_MSG_KEEPALIVE: {
        uint8_t ka_ep;
        uint8_t ka_map;
        if (len != WMAS_MESH_LEN_KEEPALIVE) {
            ctx->stat_rx_malformed++;
            return WMAS_MESH_ERR_FRAME;
        }
        ka_ep = frame[1] & WMAS_CTRL_EPOCH_MASK;
        ka_map = frame[2] & WMAS_CTRL_MAP_ID_MASK;
        if (src_node_id < WMAS_MESH_MAX_NODES) {
            ctx->nodes[src_node_id].last_epoch = ka_ep;
            ctx->nodes[src_node_id].last_map_id = ka_map;
            ctx->nodes[src_node_id].last_rx_frame = f24;
            ctx->nodes[src_node_id].seen = 1u;
        }
        /* Keepalive is liveness-only: never exits Map 0 fallback (D sec 6). */
        if (ctx->state == WMAS_MESH_STATE_SYNC) {
            ctx->hb_seen = 1u;
            ctx->last_hb_rx_frame = f24;
        }
        return WMAS_MESH_OK;
    }

    case WMAS_MESH_MSG_ACK:
        if (len != WMAS_MESH_LEN_ACK) {
            ctx->stat_rx_malformed++;
            return WMAS_MESH_ERR_FRAME;
        }
        if (ctx->state == WMAS_MESH_STATE_SYNC) {
            ctx->hb_seen = 1u;
            ctx->last_hb_rx_frame = f24;
        }
        handle_ack(ctx, src_node_id, get_be16(&frame[1]), f24);
        return WMAS_MESH_OK;

    case WMAS_MESH_MSG_HOP_ANNOUNCE: {
        uint8_t rx_ep;
        uint8_t rx_next_ep;
        uint8_t rx_map;
        uint32_t rx_tgt;
        uint8_t delta;

        if (len != WMAS_MESH_LEN_HOP_ANNOUNCE) {
            ctx->stat_rx_malformed++;
            return WMAS_MESH_ERR_FRAME;
        }
        if (ctx->state != WMAS_MESH_STATE_SYNC) {
            ctx->stat_announce_ignored_map0++;
            return WMAS_MESH_OK;
        }
        rx_ep = frame[1] & WMAS_CTRL_EPOCH_MASK;
        rx_next_ep = frame[2] & WMAS_CTRL_EPOCH_MASK;
        rx_map = frame[3] & WMAS_CTRL_MAP_ID_MASK;
        rx_tgt = get_be32(&frame[8]) & WMAS_FRAME_COUNTER_MASK;
        delta = (uint8_t)((rx_ep - ctx->epoch) & WMAS_CTRL_EPOCH_MASK);
        if (delta == 0u) {
            uint8_t expected = (ctx->pending.active != 0u &&
                                ctx->pending.epoch == rx_ep)
                                   ? ctx->pending.map_id
                                   : ctx->active_map_id;
            if (rx_map != expected) {
                enter_map0_fallback(ctx, f24, WMAS_MESH_CAUSE_MAP_CONFLICT);
                return WMAS_MESH_OK;
            }
            ctx->hb_seen = 1u;
            ctx->last_hb_rx_frame = f24;
            return WMAS_MESH_OK;
        }
        if (delta <= ctx->cfg.epoch_forward_window) {
            ctx->epoch = rx_ep;
            ctx->hb_seen = 1u;
            ctx->last_hb_rx_frame = f24;
            ctx->pending.active = 1u;
            ctx->pending.epoch = rx_next_ep;
            ctx->pending.map_id = rx_map;
            ctx->pending.target_frame = rx_tgt;
            ctx->pending.released = 1u;
            return WMAS_MESH_OK;
        }
        enter_map0_fallback(ctx, f24, WMAS_MESH_CAUSE_EPOCH_DIVERGE);
        return WMAS_MESH_OK;
    }

    case WMAS_MESH_MSG_STATE_REQ:
        if (len != WMAS_MESH_LEN_STATE_REQ) {
            ctx->stat_rx_malformed++;
            return WMAS_MESH_ERR_FRAME;
        }
        if (src_node_id < WMAS_MESH_MAX_NODES) {
            ctx->nodes[src_node_id].last_epoch = frame[4] & WMAS_CTRL_EPOCH_MASK;
            ctx->nodes[src_node_id].last_rx_frame = f24;
            ctx->nodes[src_node_id].seen = 1u;
            ctx->nodes[src_node_id].in_fallback = 0u;
        }
        /* Coordinator answers STATE_REQ with STATE_RESP (only when synced). */
        if (ctx->state == WMAS_MESH_STATE_SYNC) {
            queue_state_resp(ctx, f24);
        }
        return WMAS_MESH_OK;

    case WMAS_MESH_MSG_STATE_RESP: {
        uint8_t r_ep;
        uint8_t r_map;
        uint8_t r_next_ep;
        uint8_t r_next_map;
        uint32_t r_tgt;
        int32_t lead;

        if (len != WMAS_MESH_LEN_STATE_RESP) {
            ctx->stat_rx_malformed++;
            return WMAS_MESH_ERR_FRAME;
        }
        r_ep = frame[1] & WMAS_CTRL_EPOCH_MASK;
        r_map = frame[2] & WMAS_CTRL_MAP_ID_MASK;
        r_next_ep = frame[3] & WMAS_CTRL_EPOCH_MASK;
        r_next_map = frame[4] & WMAS_CTRL_MAP_ID_MASK;
        r_tgt = get_be32(&frame[9]) & WMAS_FRAME_COUNTER_MASK;

        ctx->state = WMAS_MESH_STATE_SYNC;
        ctx->epoch = r_ep;
        ctx->synced_map_id = r_map;
        ctx->hb_seen = 1u;
        ctx->last_hb_rx_frame = f24;
        ctx->rv_attempts = 0u;
        ctx->rv_req_sent = 0u;
        if (ctx->holdoff_active == 0u) {
            ctx->active_map_id = r_map;
        }
        lead = wmas_frame24_diff(r_tgt, f24);
        if (lead >= (int32_t)ctx->cfg.min_apply_lead_frames) {
            memset(&ctx->pending, 0, sizeof(ctx->pending));
            ctx->pending.active = 1u;
            ctx->pending.epoch = r_next_ep;
            ctx->pending.map_id = r_next_map;
            ctx->pending.target_frame = r_tgt;
            ctx->pending.released = 1u;
        } else {
            memset(&ctx->pending, 0, sizeof(ctx->pending));
            ctx->stat_rv_resp_deferrals++;
            emit_evt(ctx, WMAS_MESH_EVT_RESP_DEFERRED, r_ep, r_map, 0u, f24,
                     r_tgt);
        }
        ctx->stat_rv_syncs++;
        emit_evt(ctx, WMAS_MESH_EVT_RENDEZVOUS_SYNC, ctx->epoch,
                 ctx->synced_map_id, 0u, f24, r_tgt);
        return WMAS_MESH_OK;
    }

    default:
        ctx->stat_rx_malformed++;
        return WMAS_MESH_ERR_FRAME;
    }
}

wmas_mesh_status_t wmas_mesh_rx(wmas_mesh_host_t *ctx,
                                const uint8_t *frame,
                                size_t len,
                                uint32_t frame_count)
{
    return wmas_mesh_rx_from(ctx, WMAS_MESH_NODE_ALL, frame, len, frame_count);
}

void wmas_mesh_tick(wmas_mesh_host_t *ctx,
                    uint32_t frame_count,
                    uint16_t sample_idx,
                    uint32_t now_us)
{
    uint32_t f24;
    (void)now_us;

    if (ctx == NULL) {
        return;
    }
    f24 = frame_count & WMAS_FRAME_COUNTER_MASK;

    /* 1. Heartbeat / mesh-loss watchdog -> deterministic Map 0 fallback. */
    if (ctx->state == WMAS_MESH_STATE_SYNC && ctx->hb_seen != 0u &&
        wmas_frame24_diff(f24, ctx->last_hb_rx_frame) >
            (int32_t)ctx->cfg.loss_timeout_frames) {
        enter_map0_fallback(ctx, f24, WMAS_MESH_CAUSE_LOSS_TIMEOUT);
    }

    /* 2. Map 0 dwell expiry after rendezvous recovery. */
    if (ctx->state == WMAS_MESH_STATE_SYNC && ctx->holdoff_active != 0u &&
        wmas_frame24_diff(f24, ctx->holdoff_until_frame) >= 0) {
        ctx->holdoff_active = 0u;
        ctx->active_map_id = ctx->synced_map_id;
        ctx->stat_map0_exits++;
        emit_evt(ctx, WMAS_MESH_EVT_MAP0_EXIT, ctx->epoch, ctx->active_map_id,
                 0u, f24, 0u);
    }

    /* 3. Cooldown expiry helper. */
    if (ctx->cooldown_active != 0u &&
        wmas_frame24_diff(f24, ctx->cooldown_until_frame) >= 0) {
        ctx->cooldown_active = 0u;
    }

    /* 4. Exact frame-counter hop activation (mesh jitter cannot move it). */
    if (ctx->pending.active != 0u &&
        wmas_frame24_diff(f24, ctx->pending.target_frame) >= 0) {
        uint32_t tgt = ctx->pending.target_frame;
        if (f24 != tgt) {
            ctx->stat_hop_missed++;
            emit_evt(ctx, WMAS_MESH_EVT_HOP_MISSED, ctx->pending.epoch,
                     ctx->pending.map_id, 0u, f24, tgt);
            memset(&ctx->pending, 0, sizeof(ctx->pending));
        } else if (ctx->state != WMAS_MESH_STATE_SYNC ||
                   ctx->holdoff_active != 0u ||
                   ctx->cooldown_active != 0u) {
            ctx->stat_hop_deferred++;
            emit_evt(ctx, WMAS_MESH_EVT_HOP_DEFERRED, ctx->pending.epoch,
                     ctx->pending.map_id, 0u, f24, tgt);
            memset(&ctx->pending, 0, sizeof(ctx->pending));
        } else {
            ctx->active_map_id = ctx->pending.map_id;
            ctx->synced_map_id = ctx->pending.map_id;
            ctx->epoch = ctx->pending.epoch;
            ctx->cooldown_active = 1u;
            ctx->cooldown_until_frame =
                wmas_frame24_add(f24, ctx->cfg.cooldown_frames);
            ctx->stat_hop_activated++;
            emit_evt(ctx, WMAS_MESH_EVT_HOP_ACTIVATED, ctx->epoch,
                     ctx->active_map_id, 0u, f24, tgt);
            memset(&ctx->pending, 0, sizeof(ctx->pending));
        }
    }

    /* 5. Pending HOP_ANNOUNCE release & bounded ARQ retry. */
    if (ctx->state == WMAS_MESH_STATE_SYNC && ctx->pending.active != 0u &&
        ctx->pending.preload_reported == 0u &&
        ctx->pending.target_mask != 0u &&
        wmas_frame24_diff(f24, ctx->pending.release_frame) >= 0 &&
        wmas_frame24_diff(f24, ctx->pending.next_tx_frame) >= 0) {
        if (ctx->pending.attempts < ctx->cfg.arq_max_attempts) {
            if (ctx->pending.attempts > 0u) {
                ctx->stat_arq_retries++;
            }
            queue_hop_announce(ctx, f24);
        } else if (ctx->pending.released != 0u) {
            ctx->pending.released = 0u;
            ctx->stat_arq_exhausted++;
            emit_evt(ctx, WMAS_MESH_EVT_ARQ_EXHAUSTED, ctx->pending.epoch,
                     ctx->pending.map_id, 0u, f24, ctx->pending.target_frame);
        }
    }

    /* 6. Periodic keepalive when synced, or STATE_REQ retry when in Map 0. */
    if (ctx->state == WMAS_MESH_STATE_SYNC) {
        if (ctx->ka_sent_once == 0u ||
            wmas_frame24_diff(f24, ctx->last_ka_tx_frame) >=
                (int32_t)ctx->cfg.keepalive_frames) {
            uint8_t buf[WMAS_MESH_LEN_KEEPALIVE];
            size_t len = wmas_mesh_pack_keepalive(buf, ctx->epoch,
                                                  ctx->active_map_id,
                                                  ++ctx->tx_seq);
            if (txq_push(ctx, buf, len) == WMAS_MESH_OK) {
                ctx->ka_sent_once = 1u;
                ctx->last_ka_tx_frame = f24;
            }
        }
    } else if (ctx->rv_req_sent != 0u &&
               ctx->rv_attempts < ctx->cfg.rv_max_attempts &&
               wmas_frame24_diff(f24, ctx->next_rv_frame) >= 0) {
        (void)wmas_mesh_request_rendezvous(ctx, f24);
    }

    /* 7. Drain one queued PDU strictly inside mesh_tx_enable window. */
    txq_drain_one(ctx, f24, sample_idx);
}
