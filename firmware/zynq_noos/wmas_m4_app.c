/*
 * wmas_m4_app.c - Unified M4 Zynq-7020 no-OS Runtime & M5 Mesh Host Coordinator.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 */
#include "wmas_m4_app.h"

#include <string.h>

/* ASSUMPTION: Default Map 0 UHF carrier inside IMDA 27d (614-698 MHz). */
#define WMAS_M4_DEFAULT_MAP0_FREQ_HZ 650000000ULL

static void emit_app(wmas_m4_app_t *app, wmas_m4_evt_type_t type,
                     uint8_t sub_type, uint8_t epoch, uint8_t map_id,
                     uint8_t profile_id, uint8_t status,
                     uint32_t frame_count, uint32_t value)
{
    if (app->on_event != NULL) {
        wmas_m4_event_t evt;
        evt.type = type;
        evt.sub_type = sub_type;
        evt.epoch = epoch;
        evt.map_id = map_id;
        evt.profile_id = profile_id;
        evt.status = status;
        evt.frame_count = frame_count & WMAS_FRAME_COUNTER_MASK;
        evt.value = value;
        app->on_event(app->event_user, &evt);
    }
}

static void on_rf_event(void *user, const wmas_ad936x_event_t *evt)
{
    wmas_m4_app_t *app = (wmas_m4_app_t *)user;
    emit_app(app, WMAS_M4_EVT_RF, (uint8_t)evt->type, app->mesh.epoch,
             app->mesh.active_map_id, evt->profile_id, evt->status,
             evt->frame_count, evt->value_us);
}

static void on_mesh_event(void *user, const wmas_mesh_event_t *evt)
{
    wmas_m4_app_t *app = (wmas_m4_app_t *)user;
    uint8_t prof;

    if (evt->type == WMAS_MESH_EVT_MAP0_FALLBACK) {
        wmas_ad936x_cancel_planned_hop(&app->rf);
        prof = app->cfg.map_profile_id[WMAS_CTRL_DEFAULT_MAP_ID];
        if (app->booted != 0u && app->rf.active_profile != prof &&
            app->rf.profiles[prof].valid != 0u &&
            app->rf.substate == WMAS_AD936X_SUB_IDLE) {
            (void)wmas_ad936x_trigger_planned_hop_now(
                &app->rf, prof, evt->frame_count, app->cur_now_us);
        }
        app->stat_map0_rf_fallbacks++;
        emit_app(app, WMAS_M4_EVT_MAP0_RF_FALLBACK, evt->cause, evt->epoch,
                 WMAS_CTRL_DEFAULT_MAP_ID, prof, 0u, evt->frame_count,
                 evt->target_frame);
    } else if (evt->type == WMAS_MESH_EVT_HOP_DEFERRED ||
               evt->type == WMAS_MESH_EVT_HOP_MISSED) {
        wmas_ad936x_cancel_planned_hop(&app->rf);
    } else if (evt->type == WMAS_MESH_EVT_MAP0_EXIT ||
               evt->type == WMAS_MESH_EVT_HOP_ACTIVATED) {
        prof = app->cfg.map_profile_id[evt->map_id & WMAS_CTRL_MAP_ID_MASK];
        if (app->booted != 0u && app->rf.active_profile != prof &&
            app->rf.profiles[prof].valid != 0u &&
            app->rf.substate == WMAS_AD936X_SUB_IDLE) {
            (void)wmas_ad936x_trigger_planned_hop_now(
                &app->rf, prof, evt->frame_count, app->cur_now_us);
        }
    }

    emit_app(app, WMAS_M4_EVT_MESH, (uint8_t)evt->type, evt->epoch,
             evt->map_id, app->cfg.map_profile_id[evt->map_id & WMAS_CTRL_MAP_ID_MASK],
             evt->cause, evt->frame_count, evt->target_frame);
}

void wmas_m4_config_default(wmas_m4_config_t *cfg)
{
    uint8_t m;

    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    wmas_ad936x_config_default(&cfg->rf_cfg);
    wmas_ul_config_default(&cfg->ul_cfg);
    wmas_mesh_config_default(&cfg->mesh_cfg);
    cfg->d7_mesh_ul_forward = 1u;
    cfg->map0_freq_hz = WMAS_M4_DEFAULT_MAP0_FREQ_HZ;
    for (m = 0u; m < WMAS_CTRL_MAP_ID_MOD; m++) {
        /* Map 0 is pinned to Fast Lock profile slot 0. */
        cfg->map_profile_id[m] = (uint8_t)(m % WMAS_AD936X_MAX_PROFILES);
    }
}

wmas_m4_status_t wmas_m4_init(wmas_m4_app_t *app,
                              const wmas_m4_config_t *cfg,
                              const wmas_m4_platform_t *plat,
                              wmas_m4_event_fn on_event,
                              void *event_user)
{
    wmas_m4_config_t eff;

    if (app == NULL || plat == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    if (plat->now_us == NULL || plat->read_frame_count == NULL ||
        plat->read_sample_idx == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    if (cfg != NULL) {
        eff = *cfg;
    } else {
        wmas_m4_config_default(&eff);
    }
    eff.map_profile_id[WMAS_CTRL_DEFAULT_MAP_ID] = 0u;

    memset(app, 0, sizeof(*app));
    app->cfg = eff;
    app->plat = *plat;
    app->on_event = on_event;
    app->event_user = event_user;

    if (wmas_ad936x_init(&app->rf, &eff.rf_cfg, &plat->rf_hal,
                         on_rf_event, app) != WMAS_AD936X_OK) {
        return WMAS_M4_ERR_RF;
    }
    if (wmas_ul_init(&app->ul, &eff.ul_cfg, &plat->ul_io) != WMAS_UL_OK) {
        return WMAS_M4_ERR_UL;
    }
    if (wmas_mesh_init(&app->mesh, &eff.mesh_cfg, &plat->mesh_io,
                       on_mesh_event, app) != WMAS_MESH_OK) {
        return WMAS_M4_ERR_MESH;
    }
    return WMAS_M4_OK;
}

wmas_m4_status_t wmas_m4_boot(wmas_m4_app_t *app)
{
    uint32_t frame;

    if (app == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    if (wmas_crc16_self_check() == 0) {
        app->stat_errors++;
        return WMAS_M4_ERR_CRC;
    }
    frame = app->plat.read_frame_count(app->plat.user) & WMAS_FRAME_COUNTER_MASK;
    app->cur_now_us = app->plat.now_us(app->plat.user);
    if (wmas_ad936x_boot_cal(&app->rf, frame) != WMAS_AD936X_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_RF;
    }
    if (wmas_ad936x_store_profile(&app->rf, 0u, app->cfg.map0_freq_hz,
                                  frame) != WMAS_AD936X_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_RF;
    }
    app->booted = 1u;
    app->frame_seen = 1u;
    app->last_frame_count = frame;
    return WMAS_M4_OK;
}

wmas_m4_status_t wmas_m4_bind_map_profile(wmas_m4_app_t *app,
                                          uint8_t map_id,
                                          uint8_t profile_id,
                                          uint64_t freq_hz)
{
    uint32_t frame;

    if (app == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    if (map_id >= WMAS_CTRL_MAP_ID_MOD ||
        profile_id >= WMAS_AD936X_MAX_PROFILES ||
        freq_hz == 0u) {
        return WMAS_M4_ERR_ARG;
    }
    if (map_id == WMAS_CTRL_DEFAULT_MAP_ID && profile_id != 0u) {
        return WMAS_M4_ERR_ARG;
    }
    frame = app->plat.read_frame_count(app->plat.user) & WMAS_FRAME_COUNTER_MASK;
    if (wmas_ad936x_store_profile(&app->rf, profile_id, freq_hz, frame) !=
        WMAS_AD936X_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_RF;
    }
    app->cfg.map_profile_id[map_id] = profile_id;
    return WMAS_M4_OK;
}

void wmas_m4_tick(wmas_m4_app_t *app)
{
    uint32_t now_us;
    uint32_t frame_count;
    uint16_t sample_idx;
    uint8_t tdd_phase;

    if (app == NULL || app->booted == 0u) {
        return;
    }
    now_us = app->plat.now_us(app->plat.user);
    frame_count = app->plat.read_frame_count(app->plat.user) &
                  WMAS_FRAME_COUNTER_MASK;
    sample_idx = app->plat.read_sample_idx(app->plat.user);
    app->cur_now_us = now_us;
    app->stat_ticks++;

    if (app->frame_seen == 0u || frame_count != app->last_frame_count) {
        app->frame_seen = 1u;
        app->last_frame_count = frame_count;
        app->stat_frames++;
    }

    /* Run mesh coordinator first so Map 0 fallback / deferrals cancel or
     * preempt any armed RF planned hop before TDD phase dispatch. */
    wmas_mesh_tick(&app->mesh, frame_count, sample_idx, now_us);

    tdd_phase = wmas_tdd_phase_from_sample(sample_idx);
    if (wmas_ad936x_on_tdd_phase(&app->rf, tdd_phase, frame_count, now_us) !=
        WMAS_AD936X_OK) {
        app->stat_errors++;
    }
}

wmas_m4_status_t wmas_m4_rx_mesh_frame(wmas_m4_app_t *app,
                                       uint8_t src_node_id,
                                       const uint8_t *frame,
                                       size_t len)
{
    uint32_t frame_count;
    wmas_mesh_status_t st;

    if (app == NULL || frame == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    app->cur_now_us = app->plat.now_us(app->plat.user);
    frame_count = app->plat.read_frame_count(app->plat.user) &
                  WMAS_FRAME_COUNTER_MASK;
    st = wmas_mesh_rx_from(&app->mesh, src_node_id, frame, len, frame_count);
    if (st != WMAS_MESH_OK) {
        app->stat_errors++;
        return (st == WMAS_MESH_ERR_CRC) ? WMAS_M4_ERR_CRC : WMAS_M4_ERR_MESH;
    }
    return WMAS_M4_OK;
}

wmas_m4_status_t wmas_m4_schedule_map_hop(wmas_m4_app_t *app,
                                          uint8_t next_epoch,
                                          uint8_t next_map_id,
                                          uint32_t target_frame)
{
    uint32_t cur_frame;
    uint8_t prof;

    if (app == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    if (next_map_id >= WMAS_CTRL_MAP_ID_MOD) {
        return WMAS_M4_ERR_ARG;
    }
    prof = app->cfg.map_profile_id[next_map_id];
    if (app->rf.profiles[prof].valid == 0u) {
        return WMAS_M4_ERR_NO_PROF;
    }
    cur_frame = app->plat.read_frame_count(app->plat.user) &
                WMAS_FRAME_COUNTER_MASK;
    if (wmas_mesh_schedule_hop(&app->mesh, next_epoch, next_map_id,
                               target_frame, cur_frame) != WMAS_MESH_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_MESH;
    }
    if (wmas_ad936x_schedule_planned_hop(&app->rf, prof, target_frame) !=
        WMAS_AD936X_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_RF;
    }
    return WMAS_M4_OK;
}

wmas_m4_status_t wmas_m4_trigger_emergency_hop(wmas_m4_app_t *app,
                                               uint64_t freq_hz,
                                               int8_t cache_profile_id)
{
    uint32_t now_us;
    uint32_t frame;

    if (app == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    now_us = app->plat.now_us(app->plat.user);
    frame = app->plat.read_frame_count(app->plat.user) & WMAS_FRAME_COUNTER_MASK;
    app->cur_now_us = now_us;
    if (wmas_ad936x_trigger_emergency_hop(&app->rf, freq_hz, cache_profile_id,
                                          frame, now_us) != WMAS_AD936X_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_RF;
    }
    return WMAS_M4_OK;
}

wmas_m4_status_t wmas_m4_service_ul_mic(wmas_m4_app_t *app,
                                        uint8_t mic_idx,
                                        const wmas_ul_cmd_in_t *in,
                                        wmas_ul_mic_state_t *out)
{
    wmas_ul_mic_state_t st_out;
    uint32_t frame;

    if (app == NULL || in == NULL) {
        return WMAS_M4_ERR_NULL;
    }
    frame = app->plat.read_frame_count(app->plat.user) & WMAS_FRAME_COUNTER_MASK;
    if (wmas_ul_step_mic(&app->ul, mic_idx, in, frame, &st_out) != WMAS_UL_OK) {
        app->stat_errors++;
        return WMAS_M4_ERR_UL;
    }
    if (app->cfg.d7_mesh_ul_forward != 0u) {
        if (wmas_mesh_queue_ul_tpc_ta(&app->mesh, mic_idx, st_out.tpc_cmd,
                                      st_out.ta_samples, frame) == WMAS_MESH_OK) {
            app->stat_ul_mesh_forwards++;
            emit_app(app, WMAS_M4_EVT_UL_MESH_FORWARD, mic_idx,
                     app->mesh.epoch, app->mesh.active_map_id,
                     st_out.tpc_cmd, st_out.ta_samples, frame,
                     (uint32_t)(uint16_t)st_out.tx_erp_dbm_q8);
        }
    }
    if (out != NULL) {
        *out = st_out;
    }
    return WMAS_M4_OK;
}
