/*
 * wmas_ad936x_ctrl.c - AD936x RF transceiver controller for Zynq-7020 no-OS.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 */
#include "wmas_ad936x_ctrl.h"

#include <string.h>

static void emit_evt(wmas_ad936x_ctrl_t *ctx, wmas_ad936x_evt_type_t type,
                     uint8_t profile_id, uint8_t status, uint32_t frame_count,
                     uint32_t value_us)
{
    if (ctx->on_event != NULL) {
        wmas_ad936x_event_t evt;
        evt.type = type;
        evt.regime = ctx->regime;
        evt.profile_id = profile_id;
        evt.status = status;
        evt.frame_count = frame_count & WMAS_FRAME_COUNTER_MASK;
        evt.value_us = value_us;
        ctx->on_event(ctx->event_user, &evt);
    }
}

static int apply_switch(wmas_ad936x_ctrl_t *ctx, wmas_tdd_dir_t dir,
                        uint8_t pa_en, uint8_t lna_en)
{
    /* Never enable PA and LNA simultaneously. */
    if (pa_en != 0u && lna_en != 0u) {
        ctx->stat_hw_errors++;
        return -1;
    }
    if (ctx->hal.rf_switch_set != NULL) {
        if (ctx->hal.rf_switch_set(ctx->hal.user, dir, pa_en, lna_en) != 0) {
            ctx->stat_hw_errors++;
            return -1;
        }
    }
    ctx->tdd_dir = dir;
    ctx->pa_en = pa_en;
    ctx->lna_en = lna_en;
    return 0;
}

static int apply_mute(wmas_ad936x_ctrl_t *ctx, uint8_t muted)
{
    if (ctx->hal.set_mute != NULL) {
        if (ctx->hal.set_mute(ctx->hal.user, muted) != 0) {
            ctx->stat_hw_errors++;
            return -1;
        }
    }
    ctx->muted = muted;
    return 0;
}

static void enter_fault(wmas_ad936x_ctrl_t *ctx, uint8_t status,
                        uint32_t frame_count, uint32_t value_us)
{
    (void)apply_switch(ctx, WMAS_TDD_DIR_GUARD1_TX_TO_RX, 0u, 0u);
    (void)apply_mute(ctx, 1u);
    ctx->substate = WMAS_AD936X_SUB_FAULT;
    ctx->r2_armed = 0u;
    emit_evt(ctx, WMAS_AD936X_EVT_FAULT, ctx->active_profile, status,
             frame_count, value_us);
}

static wmas_ad936x_status_t execute_turnaround_relock(wmas_ad936x_ctrl_t *ctx,
                                                      uint8_t is_tx,
                                                      uint32_t frame_count)
{
    uint32_t elapsed_us = 0u;
    wmas_tdd_dir_t guard_dir = is_tx ? WMAS_TDD_DIR_GUARD2_RX_TO_TX
                                     : WMAS_TDD_DIR_GUARD1_TX_TO_RX;

    ctx->stat_turnarounds++;

    /* Safe break-before-make: disable both PA and LNA before changing LO/switch. */
    if (apply_switch(ctx, guard_dir, 0u, 0u) != 0) {
        enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
        return WMAS_AD936X_ERR_HW;
    }

    if (ctx->cfg.dual_synth_tdd == 0u) {
        if (ctx->profiles[ctx->active_profile].valid == 0u) {
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_NO_PROF, frame_count, 0u);
            return WMAS_AD936X_ERR_NO_PROF;
        }
        ctx->stat_relock_calls++;
        if (ctx->hal.fastlock_recall(ctx->hal.user, ctx->active_profile,
                                     is_tx, &elapsed_us) != 0) {
            ctx->stat_hw_errors++;
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count,
                        elapsed_us);
            return WMAS_AD936X_ERR_HW;
        }
        if (elapsed_us > ctx->stat_max_relock_us) {
            ctx->stat_max_relock_us = elapsed_us;
        }
        if (elapsed_us > ctx->cfg.relock_max_us) {
            ctx->stat_relock_overruns++;
            emit_evt(ctx, WMAS_AD936X_EVT_RELOCK_OVERRUN, ctx->active_profile,
                     (uint8_t)WMAS_AD936X_ERR_TIMING, frame_count, elapsed_us);
            return WMAS_AD936X_ERR_TIMING;
        }
    }

    return WMAS_AD936X_OK;
}

static void start_regime2_now(wmas_ad936x_ctrl_t *ctx, uint8_t profile_id,
                              uint32_t frame_count, uint32_t now_us)
{
    ctx->regime = WMAS_REGIME_2_PLANNED_HOP;
    ctx->substate = WMAS_AD936X_SUB_R2_FADE_DOWN;
    ctx->r2_armed = 0u;
    ctx->r2_target_profile = profile_id;
    ctx->r2_deadline_us = now_us + ctx->cfg.r2_fade_us;
    (void)apply_mute(ctx, 1u);
    emit_evt(ctx, WMAS_AD936X_EVT_REGIME_CHANGE, profile_id,
             (uint8_t)WMAS_AD936X_OK, frame_count, ctx->cfg.r2_fade_us);
}

static wmas_ad936x_status_t step_regime2(wmas_ad936x_ctrl_t *ctx,
                                         uint32_t frame_count, uint32_t now_us)
{
    uint32_t elapsed_us = 0u;

    if (ctx->substate == WMAS_AD936X_SUB_R2_FADE_DOWN &&
        wmas_time_reached(now_us, ctx->r2_deadline_us)) {
        ctx->substate = WMAS_AD936X_SUB_R2_RECALL;
        if (apply_switch(ctx, WMAS_TDD_DIR_GUARD1_TX_TO_RX, 0u, 0u) != 0) {
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
            return WMAS_AD936X_ERR_HW;
        }
        if (ctx->hal.fastlock_recall(ctx->hal.user, ctx->r2_target_profile,
                                     1u, &elapsed_us) != 0) {
            ctx->stat_hw_errors++;
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count,
                        elapsed_us);
            return WMAS_AD936X_ERR_HW;
        }
        if (elapsed_us > ctx->cfg.r2_recall_budget_us) {
            ctx->stat_r2_budget_warn++;
        }
        ctx->active_profile = ctx->r2_target_profile;
        ctx->active_freq_hz = ctx->profiles[ctx->active_profile].freq_hz;
        ctx->substate = WMAS_AD936X_SUB_R2_FADE_UP;
        ctx->r2_deadline_us = now_us + ctx->cfg.r2_fade_us;
        (void)apply_mute(ctx, 0u);
        return WMAS_AD936X_OK;
    }

    if (ctx->substate == WMAS_AD936X_SUB_R2_FADE_UP &&
        wmas_time_reached(now_us, ctx->r2_deadline_us)) {
        ctx->regime = WMAS_REGIME_1_STEADY_TDD;
        ctx->substate = WMAS_AD936X_SUB_IDLE;
        ctx->stat_r2_hops++;
        emit_evt(ctx, WMAS_AD936X_EVT_HOP_COMPLETE, ctx->active_profile,
                 (uint8_t)WMAS_AD936X_OK, frame_count, elapsed_us);
        emit_evt(ctx, WMAS_AD936X_EVT_REGIME_CHANGE, ctx->active_profile,
                 (uint8_t)WMAS_AD936X_OK, frame_count, 0u);
    }

    return WMAS_AD936X_OK;
}

static wmas_ad936x_status_t step_regime3(wmas_ad936x_ctrl_t *ctx,
                                         uint32_t frame_count, uint32_t now_us)
{
    uint32_t elapsed_us = 0u;

    if (ctx->substate == WMAS_AD936X_SUB_R3_MUTE_TUNE) {
        if (apply_switch(ctx, WMAS_TDD_DIR_GUARD1_TX_TO_RX, 0u, 0u) != 0) {
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
            return WMAS_AD936X_ERR_HW;
        }
        if (ctx->hal.set_lo_freq(ctx->hal.user, ctx->r3_target_freq_hz,
                                 1u, &elapsed_us) != 0) {
            ctx->stat_hw_errors++;
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count,
                        elapsed_us);
            return WMAS_AD936X_ERR_HW;
        }
        if (elapsed_us > ctx->cfg.r3_tune_budget_us) {
            ctx->stat_r3_budget_warn++;
        }
        ctx->active_freq_hz = ctx->r3_target_freq_hz;
        if (ctx->r3_cache_profile >= 0 &&
            (uint8_t)ctx->r3_cache_profile < WMAS_AD936X_MAX_PROFILES &&
            ctx->hal.fastlock_store != NULL) {
            uint8_t slot = (uint8_t)ctx->r3_cache_profile;
            if (ctx->hal.fastlock_store(ctx->hal.user, slot,
                                        ctx->r3_target_freq_hz) != 0) {
                ctx->stat_hw_errors++;
                enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count,
                            elapsed_us);
                return WMAS_AD936X_ERR_HW;
            }
            ctx->profiles[slot].valid = 1u;
            ctx->profiles[slot].freq_hz = ctx->r3_target_freq_hz;
            ctx->profiles[slot].last_stored_frame =
                frame_count & WMAS_FRAME_COUNTER_MASK;
            ctx->active_profile = slot;
        }
        ctx->substate = WMAS_AD936X_SUB_R3_MUTE_HOLD;
        return WMAS_AD936X_OK;
    }

    if (ctx->substate == WMAS_AD936X_SUB_R3_MUTE_HOLD &&
        wmas_time_reached(now_us, ctx->r3_mute_deadline_us)) {
        if (apply_mute(ctx, 0u) != 0) {
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
            return WMAS_AD936X_ERR_HW;
        }
        ctx->regime = WMAS_REGIME_1_STEADY_TDD;
        ctx->substate = WMAS_AD936X_SUB_IDLE;
        ctx->stat_r3_hops++;
        emit_evt(ctx, WMAS_AD936X_EVT_HOP_COMPLETE, ctx->active_profile,
                 (uint8_t)WMAS_AD936X_OK, frame_count, ctx->cfg.r3_mute_us);
        emit_evt(ctx, WMAS_AD936X_EVT_REGIME_CHANGE, ctx->active_profile,
                 (uint8_t)WMAS_AD936X_OK, frame_count, 0u);
    }

    return WMAS_AD936X_OK;
}

static wmas_ad936x_status_t run_temp_refresh_now(wmas_ad936x_ctrl_t *ctx,
                                                 uint32_t frame_count)
{
    if (ctx->hal.temp_refresh != NULL) {
        if (ctx->hal.temp_refresh(ctx->hal.user) != 0) {
            ctx->stat_hw_errors++;
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
            return WMAS_AD936X_ERR_HW;
        }
    }
    ctx->temp_refresh_pending = 0u;
    ctx->stat_temp_refresh_done++;
    emit_evt(ctx, WMAS_AD936X_EVT_TEMP_REFRESH, ctx->active_profile,
             (uint8_t)WMAS_AD936X_OK, frame_count, 0u);
    return WMAS_AD936X_OK;
}

uint8_t wmas_tdd_phase_from_sample(uint16_t sample_idx)
{
    if (sample_idx <= WMAS_DL_SYNC_END_SAMPLE) {
        return WMAS_TDD_PHASE_DL_SYNC;
    }
    if (sample_idx <= WMAS_DL_DATA_END_SAMPLE) {
        return (uint8_t)(WMAS_TDD_PHASE_DL_DATA_FIRST +
                         (sample_idx - WMAS_DL_DATA_START_SAMPLE) /
                             WMAS_SYM_SAMPLES);
    }
    if (sample_idx <= WMAS_GUARD1_END_SAMPLE) {
        return WMAS_TDD_PHASE_GUARD;
    }
    if (sample_idx <= WMAS_UL_SYNC_END_SAMPLE) {
        return WMAS_TDD_PHASE_UL_SYNC;
    }
    if (sample_idx <= WMAS_UL_DATA_END_SAMPLE) {
        return (uint8_t)(WMAS_TDD_PHASE_UL_DATA_FIRST +
                         (sample_idx - WMAS_UL_DATA_START_SAMPLE) /
                             WMAS_SYM_SAMPLES);
    }
    return WMAS_TDD_PHASE_GUARD;
}

void wmas_ad936x_config_default(wmas_ad936x_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->dual_synth_tdd = 0u;
    cfg->relock_max_us = WMAS_TURNAROUND_RELOCK_US;
    cfg->r2_recall_budget_us = WMAS_AD936X_REGIME2_RECALL_US;
    cfg->r2_fade_us = WMAS_AD936X_REGIME2_FADE_US;
    cfg->r3_tune_budget_us = WMAS_AD936X_REGIME3_TUNE_US;
    cfg->r3_mute_us = WMAS_AD936X_REGIME3_MUTE_DEF_US;
}

wmas_ad936x_status_t wmas_ad936x_init(wmas_ad936x_ctrl_t *ctx,
                                      const wmas_ad936x_config_t *cfg,
                                      const wmas_ad936x_hal_t *hal,
                                      wmas_ad936x_event_fn on_event,
                                      void *event_user)
{
    wmas_ad936x_config_t eff;

    if (ctx == NULL || hal == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (hal->fastlock_recall == NULL || hal->set_lo_freq == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (cfg != NULL) {
        eff = *cfg;
    } else {
        wmas_ad936x_config_default(&eff);
    }
    if (eff.relock_max_us == 0u ||
        eff.relock_max_us > WMAS_GUARD_US_FLOOR) {
        eff.relock_max_us = WMAS_TURNAROUND_RELOCK_US;
    }
    if (eff.r2_recall_budget_us == 0u) {
        eff.r2_recall_budget_us = WMAS_AD936X_REGIME2_RECALL_US;
    }
    if (eff.r2_fade_us == 0u) {
        eff.r2_fade_us = WMAS_AD936X_REGIME2_FADE_US;
    }
    if (eff.r3_tune_budget_us == 0u) {
        eff.r3_tune_budget_us = WMAS_AD936X_REGIME3_TUNE_US;
    }
    if (eff.r3_mute_us < WMAS_AD936X_REGIME3_MUTE_MIN_US) {
        eff.r3_mute_us = WMAS_AD936X_REGIME3_MUTE_MIN_US;
    } else if (eff.r3_mute_us > WMAS_AD936X_REGIME3_MUTE_MAX_US) {
        eff.r3_mute_us = WMAS_AD936X_REGIME3_MUTE_MAX_US;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = eff;
    ctx->hal = *hal;
    ctx->on_event = on_event;
    ctx->event_user = event_user;
    ctx->regime = WMAS_REGIME_1_STEADY_TDD;
    ctx->substate = WMAS_AD936X_SUB_IDLE;
    ctx->tdd_dir = WMAS_TDD_DIR_GUARD1_TX_TO_RX;
    ctx->r3_cache_profile = -1;
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_boot_cal(wmas_ad936x_ctrl_t *ctx,
                                          uint32_t frame_count)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->hal.boot_cal != NULL) {
        if (ctx->hal.boot_cal(ctx->hal.user) != 0) {
            ctx->stat_hw_errors++;
            enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, frame_count, 0u);
            return WMAS_AD936X_ERR_HW;
        }
    }
    ctx->boot_calibrated = 1u;
    ctx->regime = WMAS_REGIME_1_STEADY_TDD;
    ctx->substate = WMAS_AD936X_SUB_IDLE;
    (void)apply_mute(ctx, 0u);
    emit_evt(ctx, WMAS_AD936X_EVT_BOOT_CAL, ctx->active_profile,
             (uint8_t)WMAS_AD936X_OK, frame_count, 0u);
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_store_profile(wmas_ad936x_ctrl_t *ctx,
                                               uint8_t profile_id,
                                               uint64_t freq_hz,
                                               uint32_t frame_count)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (profile_id >= WMAS_AD936X_MAX_PROFILES || freq_hz == 0u) {
        return WMAS_AD936X_ERR_ARG;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    /* Never run VCO calibration during active Regime 1/2/3 frame switching. */
    if (ctx->substate != WMAS_AD936X_SUB_IDLE) {
        return WMAS_AD936X_ERR_BUSY;
    }
    if (ctx->tdd_phase_seen != 0u && ctx->in_break == 0u) {
        return WMAS_AD936X_ERR_BUSY;
    }
    if (ctx->hal.fastlock_store != NULL) {
        if (ctx->hal.fastlock_store(ctx->hal.user, profile_id, freq_hz) != 0) {
            ctx->stat_hw_errors++;
            return WMAS_AD936X_ERR_HW;
        }
    }
    ctx->profiles[profile_id].valid = 1u;
    ctx->profiles[profile_id].freq_hz = freq_hz;
    ctx->profiles[profile_id].last_stored_frame =
        frame_count & WMAS_FRAME_COUNTER_MASK;
    if (ctx->active_freq_hz == 0u) {
        ctx->active_profile = profile_id;
        ctx->active_freq_hz = freq_hz;
    }
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_enter_break(wmas_ad936x_ctrl_t *ctx,
                                             uint32_t frame_count)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    ctx->in_break = 1u;
    (void)apply_switch(ctx, WMAS_TDD_DIR_GUARD1_TX_TO_RX, 0u, 0u);
    if (ctx->temp_refresh_pending != 0u &&
        ctx->substate == WMAS_AD936X_SUB_IDLE) {
        return run_temp_refresh_now(ctx, frame_count);
    }
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_exit_break(wmas_ad936x_ctrl_t *ctx)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    ctx->in_break = 0u;
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_request_temp_refresh(wmas_ad936x_ctrl_t *ctx,
                                                      uint32_t frame_count)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    /* A sec 7: temp refresh is strictly deferred to breaks. */
    if (ctx->in_break != 0u && ctx->substate == WMAS_AD936X_SUB_IDLE) {
        return run_temp_refresh_now(ctx, frame_count);
    }
    ctx->temp_refresh_pending = 1u;
    ctx->stat_temp_refresh_deferred++;
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_schedule_planned_hop(wmas_ad936x_ctrl_t *ctx,
                                                      uint8_t profile_id,
                                                      uint32_t target_frame)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    if (profile_id >= WMAS_AD936X_MAX_PROFILES) {
        return WMAS_AD936X_ERR_ARG;
    }
    if (ctx->profiles[profile_id].valid == 0u) {
        return WMAS_AD936X_ERR_NO_PROF;
    }
    if (ctx->substate == WMAS_AD936X_SUB_FAULT) {
        return WMAS_AD936X_ERR_BUSY;
    }
    ctx->r2_armed = 1u;
    ctx->r2_target_profile = profile_id;
    ctx->r2_target_frame = target_frame & WMAS_FRAME_COUNTER_MASK;
    return WMAS_AD936X_OK;
}

void wmas_ad936x_cancel_planned_hop(wmas_ad936x_ctrl_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->r2_armed = 0u;
}

wmas_ad936x_status_t wmas_ad936x_trigger_planned_hop_now(
    wmas_ad936x_ctrl_t *ctx, uint8_t profile_id, uint32_t frame_count,
    uint32_t now_us)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    if (profile_id >= WMAS_AD936X_MAX_PROFILES) {
        return WMAS_AD936X_ERR_ARG;
    }
    if (ctx->profiles[profile_id].valid == 0u) {
        return WMAS_AD936X_ERR_NO_PROF;
    }
    if (ctx->substate != WMAS_AD936X_SUB_IDLE) {
        return WMAS_AD936X_ERR_BUSY;
    }
    start_regime2_now(ctx, profile_id, frame_count, now_us);
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_trigger_emergency_hop(
    wmas_ad936x_ctrl_t *ctx, uint64_t freq_hz, int8_t cache_profile_id,
    uint32_t frame_count, uint32_t now_us)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    if (freq_hz == 0u ||
        cache_profile_id < -1 ||
        cache_profile_id >= (int8_t)WMAS_AD936X_MAX_PROFILES) {
        return WMAS_AD936X_ERR_ARG;
    }
    if (ctx->substate == WMAS_AD936X_SUB_FAULT) {
        return WMAS_AD936X_ERR_BUSY;
    }
    /* Regime 3 preempts Regime 1 and Regime 2 as a last resort. */
    ctx->r2_armed = 0u;
    ctx->regime = WMAS_REGIME_3_EMERGENCY_HOP;
    ctx->substate = WMAS_AD936X_SUB_R3_MUTE_TUNE;
    ctx->r3_target_freq_hz = freq_hz;
    ctx->r3_cache_profile = cache_profile_id;
    ctx->r3_mute_deadline_us = now_us + ctx->cfg.r3_mute_us;
    ctx->r3_cur_frame = frame_count & WMAS_FRAME_COUNTER_MASK;
    (void)apply_switch(ctx, WMAS_TDD_DIR_GUARD1_TX_TO_RX, 0u, 0u);
    (void)apply_mute(ctx, 1u);
    emit_evt(ctx, WMAS_AD936X_EVT_REGIME_CHANGE, ctx->active_profile,
             (uint8_t)WMAS_AD936X_OK, frame_count, ctx->cfg.r3_mute_us);
    return WMAS_AD936X_OK;
}

wmas_ad936x_status_t wmas_ad936x_on_tdd_phase(wmas_ad936x_ctrl_t *ctx,
                                              uint8_t tdd_phase,
                                              uint32_t frame_count,
                                              uint32_t now_us)
{
    uint32_t f24 = frame_count & WMAS_FRAME_COUNTER_MASK;
    uint8_t prev;
    wmas_ad936x_status_t st = WMAS_AD936X_OK;

    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (tdd_phase > WMAS_TDD_PHASE_UL_DATA_LAST) {
        return WMAS_AD936X_ERR_ARG;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    if (ctx->substate == WMAS_AD936X_SUB_FAULT) {
        return WMAS_AD936X_ERR_BUSY;
    }

    prev = ctx->last_tdd_phase;
    ctx->last_tdd_phase = tdd_phase;
    ctx->tdd_phase_seen = 1u;

    /* Advance active Regime 2 or Regime 3 sequencing first. */
    if (ctx->regime == WMAS_REGIME_2_PLANNED_HOP) {
        return step_regime2(ctx, f24, now_us);
    }
    if (ctx->regime == WMAS_REGIME_3_EMERGENCY_HOP) {
        return step_regime3(ctx, f24, now_us);
    }

    /* Check armed Regime 2 planned hop at exact frame counter match. */
    if (ctx->r2_armed != 0u && f24 == ctx->r2_target_frame) {
        start_regime2_now(ctx, ctx->r2_target_profile, f24, now_us);
        return WMAS_AD936X_OK;
    }

    /* Regime 1 steady-state TDD turnaround sequencing. */
    if (ctx->in_break != 0u) {
        return WMAS_AD936X_OK;
    }

    if (tdd_phase == WMAS_TDD_PHASE_GUARD) {
        if (prev <= WMAS_TDD_PHASE_DL_DATA_LAST &&
            ctx->tdd_dir != WMAS_TDD_DIR_GUARD1_TX_TO_RX) {
            st = execute_turnaround_relock(ctx, 0u, f24);
        } else if (prev >= WMAS_TDD_PHASE_UL_SYNC &&
                   ctx->tdd_dir != WMAS_TDD_DIR_GUARD2_RX_TO_TX) {
            st = execute_turnaround_relock(ctx, 1u, f24);
        }
    } else if (tdd_phase <= WMAS_TDD_PHASE_DL_DATA_LAST) {
        if (ctx->tdd_dir != WMAS_TDD_DIR_DL_TX) {
            if (apply_switch(ctx, WMAS_TDD_DIR_DL_TX, 1u, 0u) != 0) {
                enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, f24, 0u);
                return WMAS_AD936X_ERR_HW;
            }
        }
    } else {
        if (ctx->tdd_dir != WMAS_TDD_DIR_UL_RX) {
            if (apply_switch(ctx, WMAS_TDD_DIR_UL_RX, 0u, 1u) != 0) {
                enter_fault(ctx, (uint8_t)WMAS_AD936X_ERR_HW, f24, 0u);
                return WMAS_AD936X_ERR_HW;
            }
        }
    }

    return st;
}

wmas_ad936x_status_t wmas_ad936x_clear_fault(wmas_ad936x_ctrl_t *ctx)
{
    if (ctx == NULL) {
        return WMAS_AD936X_ERR_NULL;
    }
    if (ctx->boot_calibrated == 0u) {
        return WMAS_AD936X_ERR_NOT_READY;
    }
    if (ctx->substate == WMAS_AD936X_SUB_FAULT) {
        ctx->regime = WMAS_REGIME_1_STEADY_TDD;
        ctx->substate = WMAS_AD936X_SUB_IDLE;
        (void)apply_mute(ctx, 0u);
    }
    return WMAS_AD936X_OK;
}
