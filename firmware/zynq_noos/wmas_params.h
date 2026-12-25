/*
 * wmas_params.h - Normative WMAS constants mirrored from params/ YAML files.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 * Every normative constant cites its params/ YAML source key.
 * Values not specified in params/ YAML files are tagged with ASSUMPTION.
 */
#ifndef WMAS_PARAMS_H
#define WMAS_PARAMS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* PHY numerology (params/phy_numerology.yaml)                         */
/* ------------------------------------------------------------------ */
#define WMAS_F_S_HZ                  9600000u  /* f_s */
#define WMAS_SUPERFRAME_SAMPLES      4800u     /* superframe_samples */
#define WMAS_SUPERFRAME_US           500u      /* superframe_us (500.00 us) */
#define WMAS_FRAMES_PER_S            2000u     /* frames_per_s */
#define WMAS_SYM_SAMPLES             276u      /* sym_samples */
#define WMAS_GUARD_SAMPLES           330u      /* guard_samples */
#define WMAS_GUARD_US_FLOOR          34u       /* guard_us = 34.375 us (floor) */
#define WMAS_TURNAROUND_RELOCK_US    25u       /* turnaround_relock_us (A sec 7) */
#define WMAS_COEX_SETUP_SAMPLES      2u        /* coex_setup_samples */
#define WMAS_N_MICS                  6u        /* n_mics */
#define WMAS_N_PAIRS_NOMINAL         10u       /* n_pairs_nominal */
#define WMAS_N_PAIRS_FALLBACK        8u        /* n_pairs_fallback */
#define WMAS_FRAME_COUNTER_BITS      24u       /* frame_counter_bits */
#define WMAS_FRAME_COUNTER_MASK      0x00FFFFFFu

/* ------------------------------------------------------------------ */
/* Coexistence windows (params/coex_windows.yaml)                      */
/* ------------------------------------------------------------------ */
#define WMAS_DL_SYNC_START_SAMPLE    0u        /* dl_sync_start_sample */
#define WMAS_DL_SYNC_END_SAMPLE      275u      /* dl_sync_end_sample */
#define WMAS_DL_DATA_START_SAMPLE    276u      /* dl_data_start_sample */
#define WMAS_DL_DATA_END_SAMPLE      2483u     /* dl_data_end_sample */
#define WMAS_GUARD1_START_SAMPLE     2484u     /* guard1_start_sample */
#define WMAS_GUARD1_END_SAMPLE       2813u     /* guard1_end_sample */
#define WMAS_UL_SYNC_START_SAMPLE    2814u     /* ul_sync_start_sample */
#define WMAS_UL_SYNC_END_SAMPLE      3089u     /* ul_sync_end_sample */
#define WMAS_UL_DATA_START_SAMPLE    3090u     /* ul_data_start_sample */
#define WMAS_UL_DATA_END_SAMPLE      4469u     /* ul_data_end_sample */
#define WMAS_GUARD2_START_SAMPLE     4470u     /* guard2_start_sample */
#define WMAS_GUARD2_END_SAMPLE       4799u     /* guard2_end_sample */
#define WMAS_D7_PRELOAD_LEAD_MS      50u       /* d7_mesh_preload_lead_ms */

/* ------------------------------------------------------------------ */
/* tdd_phase[3:0] codes (params/phy_ctrl_ta.yaml, B sec 15)            */
/* ------------------------------------------------------------------ */
#define WMAS_TDD_PHASE_DL_SYNC       0u        /* tdd_phase_code_dl_sync */
#define WMAS_TDD_PHASE_DL_DATA_FIRST 1u        /* tdd_phase_code_dl_data_first */
#define WMAS_TDD_PHASE_DL_DATA_LAST  8u        /* tdd_phase_code_dl_data_last */
#define WMAS_TDD_PHASE_GUARD         9u        /* tdd_phase_code_guard */
#define WMAS_TDD_PHASE_UL_SYNC       10u       /* tdd_phase_code_ul_sync */
#define WMAS_TDD_PHASE_UL_DATA_FIRST 11u       /* tdd_phase_code_ul_data_first */
#define WMAS_TDD_PHASE_UL_DATA_LAST  15u       /* tdd_phase_code_ul_data_last */

/* ------------------------------------------------------------------ */
/* UL power control (D4) & timing advance (params/phy_ctrl_ta.yaml)    */
/* Note: params/phy_ctrl_ta.yaml sets ul_pc_slew_db_per_s = 20.0 dB/s; */
/* per-frame 1 dB stepping at 2000 frames/s yields up to 2000 dB/s.    */
/* ------------------------------------------------------------------ */
#define WMAS_UL_PC_TARGET_Q8         (-14080)  /* -55.0 dBm * 256 (ul_pc_target_dbm) */
#define WMAS_UL_PC_DEADBAND_Q8       256       /* 1.0 dB * 256 (ul_pc_deadband_db) */
#define WMAS_UL_PC_STEP_Q8           256       /* 1.0 dB * 256 (ul_pc_step_db) */
#define WMAS_UL_PC_RANGE_DB          30u       /* ul_pc_range_db */
#define WMAS_UL_PC_MIN_ERP_Q8        (-4864)   /* -19.0 dBm * 256 (ul_pc_min_erp_dbm) */
#define WMAS_UL_PC_MAX_ERP_Q8        2816      /* +11.0 dBm * 256 (ul_erp_dbm) */
#define WMAS_UL_PC_SLEW_MIN_DB_PER_S 20u       /* ul_pc_slew_db_per_s (D4) */
#define WMAS_UL_PC_MAX_STEPS_PER_CMD 1u        /* ul_pc_max_steps_per_cmd */
#define WMAS_UL_PC_UPDATE_FRAMES     1u        /* ul_pc_update_interval_frames */

#define WMAS_TA_RES_SAMPLES          1u        /* ta_resolution_samples */
#define WMAS_TA_MAX_SAMPLES          7u        /* ta_max_samples */
#define WMAS_TA_TRACKING_ERR_SAMPLES 1         /* ta_tracking_error_samples */
#define WMAS_TA_UPDATE_FRAMES        1u        /* ta_update_interval_frames */
#define WMAS_D1_NOMINAL_RADIUS_M     50u       /* d1_nominal_radius_m */
#define WMAS_D1_FALLBACK_RADIUS_M    30u       /* d1_fallback_radius_m */
#define WMAS_SPEED_OF_LIGHT_M_PER_S  299792458u /* speed_of_light_m_per_s */

/* ------------------------------------------------------------------ */
/* Control plane & mesh (params/ctrl_plane.yaml)                       */
/* ------------------------------------------------------------------ */
#define WMAS_CTRL_EPOCH_BITS         4u        /* ctrl_epoch_bits */
#define WMAS_CTRL_EPOCH_MOD          16u       /* 1 << ctrl_epoch_bits */
#define WMAS_CTRL_EPOCH_MASK         0x0Fu
#define WMAS_CTRL_MAP_ID_BITS        4u        /* ctrl_map_id_bits */
#define WMAS_CTRL_MAP_ID_MOD         16u       /* 1 << ctrl_map_id_bits */
#define WMAS_CTRL_MAP_ID_MASK        0x0Fu
#define WMAS_CTRL_ACT_DELTA_BITS     12u       /* ctrl_activation_delta_bits */
#define WMAS_CTRL_ACT_DELTA_MAX      4095u     /* (1 << 12) - 1 */
#define WMAS_CTRL_DEFAULT_MAP_ID     0u        /* ctrl_default_map_id (Map 0) */
#define WMAS_CTRL_CRC_POLY           0x1021u   /* ctrl_crc_poly */
#define WMAS_CTRL_CRC_INIT           0xFFFFu   /* ctrl_crc_init */
#define WMAS_CTRL_CRC_XOROUT         0x0000u   /* ctrl_crc_xorout */
#define WMAS_CTRL_CRC_CHECK          0x29B1u   /* ctrl_crc_check ("123456789") */
#define WMAS_REMAP_DWELL_FRAMES      100u      /* remap_dwell_frames (50 ms) */
#define WMAS_REMAP_COOLDOWN_FRAMES   100u      /* remap_cooldown_frames (50 ms) */
#define WMAS_D7_PRELOAD_LEAD_FRAMES  100u      /* d7_mesh_preload_lead_frames (50 ms) */

/* ------------------------------------------------------------------ */
/* Shared portable wrap-safe arithmetic helpers                        */
/* ------------------------------------------------------------------ */
static inline int wmas_time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static inline int32_t wmas_frame24_diff(uint32_t a, uint32_t b)
{
    uint32_t d = (a - b) & WMAS_FRAME_COUNTER_MASK;
    return (d >= 0x00800000u) ? ((int32_t)d - 0x01000000) : (int32_t)d;
}

static inline uint32_t wmas_frame24_add(uint32_t base, uint32_t delta)
{
    return (base + delta) & WMAS_FRAME_COUNTER_MASK;
}

#ifdef __cplusplus
}
#endif
#endif /* WMAS_PARAMS_H */
