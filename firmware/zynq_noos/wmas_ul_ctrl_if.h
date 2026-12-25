/*
 * wmas_ul_ctrl_if.h - Register/control interface for UL closed-loop power
 *                     control (D4, B sec 12) and timing advance (B sec 13).
 *
 * Matches rtl/ul_ctrl_sync_top.sv, rtl/ul_pc_fsm.sv, rtl/ul_ta_ctrl.sv, and
 * params/phy_ctrl_ta.yaml:
 *   - UL PC target -55.0 dBm, +-1.0 dB inclusive deadband, 1.0 dB step,
 *     [-19.0, +11.0] dBm clamp (30 dB range), pre-clamp 2-bit tpc_cmd
 *     (01=+1, 00=hold, 11=-1; 10 reserved), reset_erp -> +11.0 dBm + hold.
 *   - Slew rate: params/phy_ctrl_ta.yaml specifies ul_pc_slew_db_per_s = 20.0
 *     dB/s (note: prompt mentioned >= 10 dB/s; per-frame 1 dB updates at
 *     2000 frames/s achieve up to 2000 dB/s, exceeding both bounds).
 *   - UL TA: W1 round-half-away-from-zero Q10.6 -> signed 8-bit sample error,
 *     +-1 sample inclusive deadband, 1-sample step, [0..7] clamp (109.3 m max
 *     one-way range >= 50 m nominal), pre-clamp 2-bit ta_adj_dir.
 *
 * Pure portable C99, zero dynamic allocation, callback-injected MMIO access.
 */
#ifndef WMAS_UL_CTRL_IF_H
#define WMAS_UL_CTRL_IF_H

#include "wmas_params.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ASSUMPTION: AXI-Lite register map offsets for the Zynq PS->PL wrapper
 * around rtl/ul_ctrl_sync_top.sv (one 0x20-byte bank per mic, 6 mics). */
#define WMAS_UL_REG_BANK_STRIDE      0x20u
#define WMAS_UL_REG_CTRL             0x00u
#define WMAS_UL_REG_RX_POWER_Q8      0x04u
#define WMAS_UL_REG_STATUS           0x08u
#define WMAS_UL_REG_PC_OUT           0x0Cu
#define WMAS_UL_REG_TA_OUT           0x10u
#define WMAS_UL_REG_SYNC_EST         0x14u
#define WMAS_UL_REG_SYNC_SNR         0x18u

/* CTRL register bits */
#define WMAS_UL_CTRL_PC_VALID        (1u << 0)
#define WMAS_UL_CTRL_RESET_ERP       (1u << 1)
#define WMAS_UL_CTRL_TA_OVR_EN       (1u << 2)
#define WMAS_UL_CTRL_TA_OVR_VALID    (1u << 3)
#define WMAS_UL_CTRL_TA_ERR_OVR_POS  4u
#define WMAS_UL_CTRL_TA_ERR_OVR_MASK (0xFFu << WMAS_UL_CTRL_TA_ERR_OVR_POS)

/* STATUS register bits */
#define WMAS_UL_ST_BUSY              (1u << 0)
#define WMAS_UL_ST_EST_VALID         (1u << 1)
#define WMAS_UL_ST_PC_OUT_VALID      (1u << 2)
#define WMAS_UL_ST_TA_OUT_VALID      (1u << 3)
#define WMAS_UL_ST_DONE              (1u << 4)

/* 2-bit two's-complement command encoding (ul_pc_fsm P1 / ul_ta_ctrl T3) */
#define WMAS_UL_CMD_HOLD             0u  /* 2'b00 */
#define WMAS_UL_CMD_UP               1u  /* 2'b01 (+1) */
#define WMAS_UL_CMD_RESERVED         2u  /* 2'b10 (never emitted) */
#define WMAS_UL_CMD_DOWN             3u  /* 2'b11 (-1) */

/* ASSUMPTION: bounded STATUS poll iterations for host/AXI-Lite handshake. */
#define WMAS_UL_DEFAULT_POLL_LIMIT   16u

typedef enum {
    WMAS_UL_OK            = 0,
    WMAS_UL_ERR_NULL      = 1,
    WMAS_UL_ERR_ARG       = 2,
    WMAS_UL_ERR_IO        = 3,
    WMAS_UL_ERR_TIMEOUT   = 4,
    WMAS_UL_ERR_BAD_CMD   = 5,
    WMAS_UL_ERR_SLEW_RATE = 6
} wmas_ul_status_t;

typedef struct {
    void *user;
    int (*reg_read)(void *user, uint32_t offset, uint32_t *val_out);
    int (*reg_write)(void *user, uint32_t offset, uint32_t val);
} wmas_ul_io_t;

typedef struct {
    uint32_t base_offset;
    uint32_t poll_limit;
    uint32_t pc_update_interval_frames; /* 1..100 (100 frames => 20 dB/s min) */
} wmas_ul_config_t;

typedef struct {
    int16_t  tx_erp_dbm_q8;
    int16_t  last_rx_power_q8;
    int16_t  tau_q106;
    int16_t  cfo_df_q15;
    int16_t  snr_q88;
    int8_t   timing_err_samples;
    uint8_t  tpc_cmd;
    uint8_t  ta_samples;
    uint8_t  ta_adj_dir;
    uint8_t  est_ta_samples;
    uint8_t  valid;
    uint32_t last_pc_frame;
    uint32_t last_ta_frame;
} wmas_ul_mic_state_t;

typedef struct {
    wmas_ul_config_t    cfg;
    wmas_ul_io_t        io;
    wmas_ul_mic_state_t mic[WMAS_N_MICS];

    /* Observability counters */
    uint32_t            stat_pc_updates;
    uint32_t            stat_pc_deadband_holds;
    uint32_t            stat_pc_sat_high;
    uint32_t            stat_pc_sat_low;
    uint32_t            stat_ta_updates;
    uint32_t            stat_ta_deadband_holds;
    uint32_t            stat_ta_sat_high;
    uint32_t            stat_ta_sat_low;
    uint32_t            stat_reg_errors;
    uint32_t            stat_poll_timeouts;
    uint32_t            stat_invalid_cmd_seen;
} wmas_ul_ctrl_if_t;

typedef struct {
    int16_t  rx_power_q8;
    uint8_t  reset_erp;
    uint8_t  ta_ovr_en;
    uint8_t  ta_ovr_valid;
    int8_t   ta_err_ovr;
} wmas_ul_cmd_in_t;

/* Pure bit-exact mirrors of ul_pc_fsm.sv, ul_ta_ctrl.sv, and W1 rounding. */
void wmas_ul_pc_step_q8(int16_t cur_erp_q8, int16_t rx_power_q8,
                        uint8_t reset_erp, uint8_t *tpc_cmd_out,
                        int16_t *next_erp_q8_out);

int8_t wmas_ul_ta_round_q106(int16_t tau_q106);

void wmas_ul_ta_step(uint8_t cur_ta, int8_t timing_err_samples,
                     uint8_t *ta_adj_dir_out, uint8_t *next_ta_out);

/* Round-trip TA in samples from integer millimetres (no floating point). */
uint8_t wmas_ul_ta_from_distance_mm(uint32_t distance_mm);

/* Achieved slew rate in dB/s for 1 dB step at the given frame interval. */
uint32_t wmas_ul_pc_slew_db_per_s(uint32_t update_interval_frames);

void wmas_ul_config_default(wmas_ul_config_t *cfg);

wmas_ul_status_t wmas_ul_init(wmas_ul_ctrl_if_t *ctx,
                              const wmas_ul_config_t *cfg,
                              const wmas_ul_io_t *io);

/* Issue one closed-loop UL PC (and optional TA override) update to PL regs. */
wmas_ul_status_t wmas_ul_step_mic(wmas_ul_ctrl_if_t *ctx,
                                  uint8_t mic_idx,
                                  const wmas_ul_cmd_in_t *in,
                                  uint32_t frame_count,
                                  wmas_ul_mic_state_t *out);

/* Read back latest PL UL sync/PC/TA status registers without triggering PC. */
wmas_ul_status_t wmas_ul_read_mic(wmas_ul_ctrl_if_t *ctx,
                                  uint8_t mic_idx,
                                  wmas_ul_mic_state_t *out);

#ifdef __cplusplus
}
#endif
#endif /* WMAS_UL_CTRL_IF_H */
