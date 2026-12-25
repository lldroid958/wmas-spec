/*
 * wmas_ad936x_ctrl.h - AD936x RF transceiver controller for Zynq-7020 no-OS.
 *
 * Implements the three-regime TDD policy of spec A sec 7:
 *   - Regime 1 (steady-state TDD, same LO): Fast Lock recall <= 25 us
 *     (turnaround_relock_us) inside the 34.375 us guard interval, or
 *     optional base dual-synth TDD mode (zero relock after M3 verification).
 *     No VCO calibration during switching; temp refresh deferred to breaks.
 *   - Regime 2 (planned hop, stored profile): ~100 us profile recall with
 *     1.0-1.5 ms micro-fade, executed autonomously at target_frame off the
 *     24-bit DL-sync frame counter.
 *   - Regime 3 (emergency hop, unstored frequency): ~500 us end-to-end tune
 *     with VCO cal and 2-5 ms deliberate mute; optional profile cache save.
 *
 * Pure portable C99, zero dynamic allocation, callback-injected platform HAL.
 */
#ifndef WMAS_AD936X_CTRL_H
#define WMAS_AD936X_CTRL_H

#include "wmas_params.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ASSUMPTION: AD9361/AD9364 hardware exposes 8 Fast Lock profile slots (0..7). */
#define WMAS_AD936X_MAX_PROFILES          8u
/* ASSUMPTION: Regime 2 recall budget from A sec 7 (~100 us stored recall). */
#define WMAS_AD936X_REGIME2_RECALL_US     100u
/* ASSUMPTION: Regime 2 micro-fade default 1250 us (midpoint of A sec 7 1.0-1.5 ms). */
#define WMAS_AD936X_REGIME2_FADE_US       1250u
/* ASSUMPTION: Regime 3 tune budget from A sec 7 (~500 us empirical tune). */
#define WMAS_AD936X_REGIME3_TUNE_US       500u
/* ASSUMPTION: Regime 3 deliberate mute default 3000 us (A sec 7 2-5 ms). */
#define WMAS_AD936X_REGIME3_MUTE_MIN_US   2000u
#define WMAS_AD936X_REGIME3_MUTE_MAX_US   5000u
#define WMAS_AD936X_REGIME3_MUTE_DEF_US   3000u

typedef enum {
    WMAS_AD936X_OK            = 0,
    WMAS_AD936X_ERR_NULL      = 1,
    WMAS_AD936X_ERR_ARG       = 2,
    WMAS_AD936X_ERR_NOT_READY = 3,
    WMAS_AD936X_ERR_NO_PROF   = 4,
    WMAS_AD936X_ERR_BUSY      = 5,
    WMAS_AD936X_ERR_TIMING    = 6,
    WMAS_AD936X_ERR_HW        = 7
} wmas_ad936x_status_t;

typedef enum {
    WMAS_REGIME_1_STEADY_TDD    = 1,
    WMAS_REGIME_2_PLANNED_HOP   = 2,
    WMAS_REGIME_3_EMERGENCY_HOP = 3
} wmas_ad936x_regime_t;

typedef enum {
    WMAS_AD936X_SUB_IDLE          = 0,
    WMAS_AD936X_SUB_R2_FADE_DOWN  = 1,
    WMAS_AD936X_SUB_R2_RECALL     = 2,
    WMAS_AD936X_SUB_R2_FADE_UP    = 3,
    WMAS_AD936X_SUB_R3_MUTE_TUNE  = 4,
    WMAS_AD936X_SUB_R3_MUTE_HOLD  = 5,
    WMAS_AD936X_SUB_FAULT         = 6
} wmas_ad936x_substate_t;

typedef enum {
    WMAS_TDD_DIR_DL_TX           = 0,
    WMAS_TDD_DIR_GUARD1_TX_TO_RX = 1,
    WMAS_TDD_DIR_UL_RX           = 2,
    WMAS_TDD_DIR_GUARD2_RX_TO_TX = 3
} wmas_tdd_dir_t;

typedef enum {
    WMAS_AD936X_EVT_BOOT_CAL       = 0,
    WMAS_AD936X_EVT_REGIME_CHANGE  = 1,
    WMAS_AD936X_EVT_HOP_COMPLETE   = 2,
    WMAS_AD936X_EVT_RELOCK_OVERRUN = 3,
    WMAS_AD936X_EVT_TEMP_REFRESH   = 4,
    WMAS_AD936X_EVT_FAULT          = 5
} wmas_ad936x_evt_type_t;

typedef struct {
    wmas_ad936x_evt_type_t type;
    wmas_ad936x_regime_t   regime;
    uint8_t                profile_id;
    uint8_t                status;
    uint32_t               frame_count;
    uint32_t               value_us;
} wmas_ad936x_event_t;

typedef void (*wmas_ad936x_event_fn)(void *user,
                                     const wmas_ad936x_event_t *evt);

/* Dependency-injected hardware callbacks (wrap ADI no-OS / AXI GPIO on Zynq). */
typedef struct {
    void *user;
    /* Run initial boot VCO + Fast Lock calibration (never called in R1 switching). */
    int (*boot_cal)(void *user);
    /* Store current/requested LO frequency into Fast Lock slot (0..7). */
    int (*fastlock_store)(void *user, uint8_t profile_id, uint64_t freq_hz);
    /* Recall stored Fast Lock slot for TX or RX; write measured elapsed us. */
    int (*fastlock_recall)(void *user, uint8_t profile_id, uint8_t is_tx,
                           uint32_t *elapsed_us_out);
    /* Tune to an arbitrary frequency; run_vco_cal=1 for Regime 3 unstored tune. */
    int (*set_lo_freq)(void *user, uint64_t freq_hz, uint8_t run_vco_cal,
                       uint32_t *elapsed_us_out);
    /* Set RF front-end switch/PA/LNA safely; pa_en and lna_en never both 1. */
    int (*rf_switch_set)(void *user, wmas_tdd_dir_t dir,
                         uint8_t pa_en, uint8_t lna_en);
    /* Set baseband TX/RX micro-fade or deliberate mute (1=muted, 0=active). */
    int (*set_mute)(void *user, uint8_t muted);
    /* Run deferred temperature VCO refresh (only invoked during a break). */
    int (*temp_refresh)(void *user);
} wmas_ad936x_hal_t;

typedef struct {
    uint8_t  dual_synth_tdd;      /* 1 = base dual-synth TDD (no per-frame relock) */
    uint32_t relock_max_us;       /* default WMAS_TURNAROUND_RELOCK_US (25 us) */
    uint32_t r2_recall_budget_us; /* default WMAS_AD936X_REGIME2_RECALL_US (100 us) */
    uint32_t r2_fade_us;          /* default WMAS_AD936X_REGIME2_FADE_US (1250 us) */
    uint32_t r3_tune_budget_us;   /* default WMAS_AD936X_REGIME3_TUNE_US (500 us) */
    uint32_t r3_mute_us;          /* clamped to [2000..5000] us (A sec 7) */
} wmas_ad936x_config_t;

typedef struct {
    uint8_t  valid;
    uint64_t freq_hz;
    uint32_t last_stored_frame;
} wmas_ad936x_profile_t;

typedef struct {
    wmas_ad936x_config_t   cfg;
    wmas_ad936x_hal_t      hal;
    wmas_ad936x_event_fn   on_event;
    void                  *event_user;

    uint8_t                boot_calibrated;
    uint8_t                in_break;
    uint8_t                temp_refresh_pending;
    uint8_t                muted;
    uint8_t                pa_en;
    uint8_t                lna_en;

    wmas_ad936x_regime_t   regime;
    wmas_ad936x_substate_t substate;
    wmas_tdd_dir_t         tdd_dir;
    uint8_t                last_tdd_phase;
    uint8_t                tdd_phase_seen;

    uint8_t                active_profile;
    uint64_t               active_freq_hz;
    wmas_ad936x_profile_t  profiles[WMAS_AD936X_MAX_PROFILES];

    /* Regime 2 planned-hop latch */
    uint8_t                r2_armed;
    uint8_t                r2_target_profile;
    uint32_t               r2_target_frame;
    uint32_t               r2_deadline_us;

    /* Regime 3 emergency-hop latch */
    uint64_t               r3_target_freq_hz;
    int8_t                 r3_cache_profile; /* -1 = do not cache */
    uint32_t               r3_mute_deadline_us;
    uint32_t               r3_cur_frame;

    /* Observability counters */
    uint32_t               stat_turnarounds;
    uint32_t               stat_relock_calls;
    uint32_t               stat_relock_overruns;
    uint32_t               stat_max_relock_us;
    uint32_t               stat_r2_hops;
    uint32_t               stat_r3_hops;
    uint32_t               stat_r2_budget_warn;
    uint32_t               stat_r3_budget_warn;
    uint32_t               stat_temp_refresh_deferred;
    uint32_t               stat_temp_refresh_done;
    uint32_t               stat_hw_errors;
} wmas_ad936x_ctrl_t;

/* Pure helper matching rtl/tdd_timing_gen.sv and phy_ctrl_ta.py::tdd_phase_code. */
uint8_t wmas_tdd_phase_from_sample(uint16_t sample_idx);

void wmas_ad936x_config_default(wmas_ad936x_config_t *cfg);

wmas_ad936x_status_t wmas_ad936x_init(wmas_ad936x_ctrl_t *ctx,
                                      const wmas_ad936x_config_t *cfg,
                                      const wmas_ad936x_hal_t *hal,
                                      wmas_ad936x_event_fn on_event,
                                      void *event_user);

/* Run initial boot calibration and enter Regime 1 steady-state TDD. */
wmas_ad936x_status_t wmas_ad936x_boot_cal(wmas_ad936x_ctrl_t *ctx,
                                          uint32_t frame_count);

/* Store a Fast Lock profile slot (0..7) during boot or break only. */
wmas_ad936x_status_t wmas_ad936x_store_profile(wmas_ad936x_ctrl_t *ctx,
                                               uint8_t profile_id,
                                               uint64_t freq_hz,
                                               uint32_t frame_count);

/* Enter/exit idle break window (permits deferred VCO temp refresh). */
wmas_ad936x_status_t wmas_ad936x_enter_break(wmas_ad936x_ctrl_t *ctx,
                                             uint32_t frame_count);
wmas_ad936x_status_t wmas_ad936x_exit_break(wmas_ad936x_ctrl_t *ctx);

/* Request temperature refresh; deferred automatically outside break window. */
wmas_ad936x_status_t wmas_ad936x_request_temp_refresh(wmas_ad936x_ctrl_t *ctx,
                                                      uint32_t frame_count);

/* Schedule a Regime 2 planned hop to a stored profile at exact target_frame. */
wmas_ad936x_status_t wmas_ad936x_schedule_planned_hop(wmas_ad936x_ctrl_t *ctx,
                                                      uint8_t profile_id,
                                                      uint32_t target_frame);

/* Cancel any armed Regime 2 hop (e.g. on Map 0 split-brain fallback). */
void wmas_ad936x_cancel_planned_hop(wmas_ad936x_ctrl_t *ctx);

/* Execute an immediate Regime 2 stored-profile recall (e.g. Map 0 fallback). */
wmas_ad936x_status_t wmas_ad936x_trigger_planned_hop_now(
    wmas_ad936x_ctrl_t *ctx, uint8_t profile_id, uint32_t frame_count,
    uint32_t now_us);

/* Trigger a Regime 3 emergency unstored tune (2-5 ms mute + VCO cal). */
wmas_ad936x_status_t wmas_ad936x_trigger_emergency_hop(
    wmas_ad936x_ctrl_t *ctx, uint64_t freq_hz, int8_t cache_profile_id,
    uint32_t frame_count, uint32_t now_us);

/* Drive TDD turnaround sequencing and Regime 2/3 state machines. */
wmas_ad936x_status_t wmas_ad936x_on_tdd_phase(wmas_ad936x_ctrl_t *ctx,
                                              uint8_t tdd_phase,
                                              uint32_t frame_count,
                                              uint32_t now_us);

/* Clear fault state back to Regime 1 IDLE (requires boot_calibrated=1). */
wmas_ad936x_status_t wmas_ad936x_clear_fault(wmas_ad936x_ctrl_t *ctx);

#ifdef __cplusplus
}
#endif
#endif /* WMAS_AD936X_CTRL_H */
