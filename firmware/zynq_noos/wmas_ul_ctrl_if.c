/*
 * wmas_ul_ctrl_if.c - Register/control interface for UL closed-loop power
 *                     control (D4, B sec 12) and timing advance (B sec 13).
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 */
#include "wmas_ul_ctrl_if.h"

#include <string.h>

static uint32_t mic_reg_addr(const wmas_ul_ctrl_if_t *ctx, uint8_t mic_idx,
                             uint32_t reg_offset)
{
    return ctx->cfg.base_offset +
           (uint32_t)mic_idx * WMAS_UL_REG_BANK_STRIDE + reg_offset;
}

static int16_t u16_to_s16(uint32_t raw)
{
    uint16_t u = (uint16_t)(raw & 0xFFFFu);
    return (u >= 0x8000u) ? (int16_t)((int32_t)u - 0x10000) : (int16_t)u;
}

static int8_t u8_to_s8(uint32_t raw)
{
    uint8_t u = (uint8_t)(raw & 0xFFu);
    return (u >= 0x80u) ? (int8_t)((int16_t)u - 0x100) : (int8_t)u;
}

static wmas_ul_status_t decode_mic_regs(wmas_ul_ctrl_if_t *ctx, uint8_t mic_idx,
                                        uint32_t pc_out, uint32_t ta_out,
                                        uint32_t sync_est, uint32_t sync_snr,
                                        wmas_ul_mic_state_t *st)
{
    uint8_t tpc_cmd = (uint8_t)(pc_out & 0x03u);
    uint8_t ta_dir = (uint8_t)((ta_out >> 3) & 0x03u);

    if (tpc_cmd == WMAS_UL_CMD_RESERVED || ta_dir == WMAS_UL_CMD_RESERVED) {
        ctx->stat_invalid_cmd_seen++;
        return WMAS_UL_ERR_BAD_CMD;
    }

    st->tpc_cmd = tpc_cmd;
    st->tx_erp_dbm_q8 = u16_to_s16(pc_out >> 8);
    st->ta_samples = (uint8_t)(ta_out & 0x07u);
    st->ta_adj_dir = ta_dir;
    st->timing_err_samples = u8_to_s8(ta_out >> 8);
    st->est_ta_samples = (uint8_t)((ta_out >> 16) & 0x0Fu);
    st->tau_q106 = u16_to_s16(sync_est);
    st->cfo_df_q15 = u16_to_s16(sync_est >> 16);
    st->snr_q88 = u16_to_s16(sync_snr);
    st->valid = 1u;

    (void)mic_idx;
    return WMAS_UL_OK;
}

void wmas_ul_pc_step_q8(int16_t cur_erp_q8, int16_t rx_power_q8,
                        uint8_t reset_erp, uint8_t *tpc_cmd_out,
                        int16_t *next_erp_q8_out)
{
    int32_t err_q8;
    int32_t delta_q8 = 0;
    int32_t next_q8;
    uint8_t cmd = WMAS_UL_CMD_HOLD;

    if (reset_erp != 0u) {
        if (tpc_cmd_out != NULL) {
            *tpc_cmd_out = WMAS_UL_CMD_HOLD;
        }
        if (next_erp_q8_out != NULL) {
            *next_erp_q8_out = (int16_t)WMAS_UL_PC_MAX_ERP_Q8;
        }
        return;
    }

    /* Exact ul_pc_fsm.sv semantics: strict > / < (inclusive deadband hold),
     * pre-clamp tpc_cmd decision (P1/P2). */
    err_q8 = (int32_t)WMAS_UL_PC_TARGET_Q8 - (int32_t)rx_power_q8;
    if (err_q8 > (int32_t)WMAS_UL_PC_DEADBAND_Q8) {
        cmd = WMAS_UL_CMD_UP;
        delta_q8 = (int32_t)WMAS_UL_PC_STEP_Q8;
    } else if (err_q8 < -(int32_t)WMAS_UL_PC_DEADBAND_Q8) {
        cmd = WMAS_UL_CMD_DOWN;
        delta_q8 = -(int32_t)WMAS_UL_PC_STEP_Q8;
    }

    next_q8 = (int32_t)cur_erp_q8 + delta_q8;
    if (next_q8 > (int32_t)WMAS_UL_PC_MAX_ERP_Q8) {
        next_q8 = (int32_t)WMAS_UL_PC_MAX_ERP_Q8;
    } else if (next_q8 < (int32_t)WMAS_UL_PC_MIN_ERP_Q8) {
        next_q8 = (int32_t)WMAS_UL_PC_MIN_ERP_Q8;
    }

    if (tpc_cmd_out != NULL) {
        *tpc_cmd_out = cmd;
    }
    if (next_erp_q8_out != NULL) {
        *next_erp_q8_out = (int16_t)next_q8;
    }
}

int8_t wmas_ul_ta_round_q106(int16_t tau_q106)
{
    /* Exact ul_ctrl_sync_top.sv W1: round half away from zero, sat8. */
    int32_t ext = (int32_t)tau_q106;
    int32_t abs_v = (ext < 0) ? -ext : ext;
    int32_t rnd_abs = (abs_v + 32) / 64;
    int32_t rnd = (ext < 0) ? -rnd_abs : rnd_abs;

    if (rnd > 127) {
        return 127;
    }
    if (rnd < -128) {
        return -128;
    }
    return (int8_t)rnd;
}

void wmas_ul_ta_step(uint8_t cur_ta, int8_t timing_err_samples,
                     uint8_t *ta_adj_dir_out, uint8_t *next_ta_out)
{
    uint8_t ta = (cur_ta > WMAS_TA_MAX_SAMPLES) ? WMAS_TA_MAX_SAMPLES : cur_ta;
    uint8_t dir = WMAS_UL_CMD_HOLD;

    /* Exact ul_ta_ctrl.sv semantics: strict > / < (T2 inclusive deadband),
     * pre-clamp ta_adj_dir (T3). */
    if ((int32_t)timing_err_samples > (int32_t)WMAS_TA_TRACKING_ERR_SAMPLES) {
        dir = WMAS_UL_CMD_UP;
        if (ta < WMAS_TA_MAX_SAMPLES) {
            ta = (uint8_t)(ta + WMAS_TA_RES_SAMPLES);
        }
    } else if ((int32_t)timing_err_samples <
               -(int32_t)WMAS_TA_TRACKING_ERR_SAMPLES) {
        dir = WMAS_UL_CMD_DOWN;
        if (ta > 0u) {
            ta = (uint8_t)(ta - WMAS_TA_RES_SAMPLES);
        }
    }

    if (ta_adj_dir_out != NULL) {
        *ta_adj_dir_out = dir;
    }
    if (next_ta_out != NULL) {
        *next_ta_out = ta;
    }
}

uint8_t wmas_ul_ta_from_distance_mm(uint32_t distance_mm)
{
    /* Round-half-away-from-zero: 2 * (d_mm / 1000) * f_s / c. */
    uint64_t num = (uint64_t)distance_mm * 2u * (uint64_t)WMAS_F_S_HZ;
    uint64_t den = (uint64_t)WMAS_SPEED_OF_LIGHT_M_PER_S * 1000u;
    uint64_t samples = (num + den / 2u) / den;

    if (samples > (uint64_t)WMAS_TA_MAX_SAMPLES) {
        return (uint8_t)WMAS_TA_MAX_SAMPLES;
    }
    return (uint8_t)samples;
}

uint32_t wmas_ul_pc_slew_db_per_s(uint32_t update_interval_frames)
{
    if (update_interval_frames == 0u) {
        return 0u;
    }
    /* 1.0 dB step * frames_per_s / update_interval_frames */
    return WMAS_FRAMES_PER_S / update_interval_frames;
}

void wmas_ul_config_default(wmas_ul_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->base_offset = 0u;
    cfg->poll_limit = WMAS_UL_DEFAULT_POLL_LIMIT;
    cfg->pc_update_interval_frames = WMAS_UL_PC_UPDATE_FRAMES;
}

wmas_ul_status_t wmas_ul_init(wmas_ul_ctrl_if_t *ctx,
                              const wmas_ul_config_t *cfg,
                              const wmas_ul_io_t *io)
{
    wmas_ul_config_t eff;
    uint8_t i;

    if (ctx == NULL || io == NULL ||
        io->reg_read == NULL || io->reg_write == NULL) {
        return WMAS_UL_ERR_NULL;
    }
    if (cfg != NULL) {
        eff = *cfg;
    } else {
        wmas_ul_config_default(&eff);
    }
    if (eff.poll_limit == 0u) {
        eff.poll_limit = WMAS_UL_DEFAULT_POLL_LIMIT;
    }
    if (eff.pc_update_interval_frames == 0u ||
        wmas_ul_pc_slew_db_per_s(eff.pc_update_interval_frames) <
            WMAS_UL_PC_SLEW_MIN_DB_PER_S) {
        return WMAS_UL_ERR_SLEW_RATE;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = eff;
    ctx->io = *io;
    for (i = 0u; i < WMAS_N_MICS; i++) {
        ctx->mic[i].tx_erp_dbm_q8 = (int16_t)WMAS_UL_PC_MAX_ERP_Q8;
    }
    return WMAS_UL_OK;
}

wmas_ul_status_t wmas_ul_step_mic(wmas_ul_ctrl_if_t *ctx,
                                  uint8_t mic_idx,
                                  const wmas_ul_cmd_in_t *in,
                                  uint32_t frame_count,
                                  wmas_ul_mic_state_t *out)
{
    uint32_t ctrl = WMAS_UL_CTRL_PC_VALID;
    uint32_t status = 0u;
    uint32_t pc_out = 0u;
    uint32_t ta_out = 0u;
    uint32_t sync_est = 0u;
    uint32_t sync_snr = 0u;
    uint32_t poll;
    uint32_t f24 = frame_count & WMAS_FRAME_COUNTER_MASK;
    uint8_t got_pc = 0u;
    uint8_t got_ta = 0u;
    int16_t prev_erp_q8 = 0;
    uint8_t prev_ta = 0u;
    wmas_ul_status_t st;

    if (ctx == NULL || in == NULL) {
        return WMAS_UL_ERR_NULL;
    }
    if (mic_idx >= WMAS_N_MICS) {
        return WMAS_UL_ERR_ARG;
    }
    prev_erp_q8 = ctx->mic[mic_idx].tx_erp_dbm_q8;
    prev_ta = ctx->mic[mic_idx].ta_samples;

    if (in->reset_erp != 0u) {
        ctrl |= WMAS_UL_CTRL_RESET_ERP;
    }
    if (in->ta_ovr_en != 0u) {
        ctrl |= WMAS_UL_CTRL_TA_OVR_EN;
        if (in->ta_ovr_valid != 0u) {
            ctrl |= WMAS_UL_CTRL_TA_OVR_VALID;
        }
        ctrl |= (((uint32_t)(uint8_t)in->ta_err_ovr)
                 << WMAS_UL_CTRL_TA_ERR_OVR_POS) &
                WMAS_UL_CTRL_TA_ERR_OVR_MASK;
    }

    if (ctx->io.reg_write(ctx->io.user,
                          mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_RX_POWER_Q8),
                          (uint32_t)(uint16_t)in->rx_power_q8) != 0) {
        ctx->stat_reg_errors++;
        return WMAS_UL_ERR_IO;
    }
    if (ctx->io.reg_write(ctx->io.user,
                          mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_CTRL),
                          ctrl) != 0) {
        ctx->stat_reg_errors++;
        return WMAS_UL_ERR_IO;
    }

    for (poll = 0u; poll < ctx->cfg.poll_limit; poll++) {
        if (ctx->io.reg_read(ctx->io.user,
                             mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_STATUS),
                             &status) != 0) {
            ctx->stat_reg_errors++;
            return WMAS_UL_ERR_IO;
        }
        if ((status & WMAS_UL_ST_PC_OUT_VALID) != 0u) {
            got_pc = 1u;
        }
        if ((status & WMAS_UL_ST_TA_OUT_VALID) != 0u) {
            got_ta = 1u;
        }
        if (got_pc != 0u &&
            (in->ta_ovr_en == 0u || in->ta_ovr_valid == 0u || got_ta != 0u)) {
            break;
        }
    }
    if (got_pc == 0u ||
        (in->ta_ovr_en != 0u && in->ta_ovr_valid != 0u && got_ta == 0u)) {
        ctx->stat_poll_timeouts++;
        return WMAS_UL_ERR_TIMEOUT;
    }

    if (ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_PC_OUT),
                         &pc_out) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_TA_OUT),
                         &ta_out) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_SYNC_EST),
                         &sync_est) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_SYNC_SNR),
                         &sync_snr) != 0) {
        ctx->stat_reg_errors++;
        return WMAS_UL_ERR_IO;
    }

    st = decode_mic_regs(ctx, mic_idx, pc_out, ta_out, sync_est, sync_snr,
                         &ctx->mic[mic_idx]);
    if (st != WMAS_UL_OK) {
        return st;
    }

    ctx->mic[mic_idx].last_rx_power_q8 = in->rx_power_q8;
    ctx->mic[mic_idx].last_pc_frame = f24;
    ctx->stat_pc_updates++;
    if (ctx->mic[mic_idx].tpc_cmd == WMAS_UL_CMD_HOLD) {
        ctx->stat_pc_deadband_holds++;
    } else if (ctx->mic[mic_idx].tpc_cmd == WMAS_UL_CMD_UP &&
               prev_erp_q8 == (int16_t)WMAS_UL_PC_MAX_ERP_Q8 &&
               ctx->mic[mic_idx].tx_erp_dbm_q8 ==
                   (int16_t)WMAS_UL_PC_MAX_ERP_Q8) {
        ctx->stat_pc_sat_high++;
    } else if (ctx->mic[mic_idx].tpc_cmd == WMAS_UL_CMD_DOWN &&
               prev_erp_q8 == (int16_t)WMAS_UL_PC_MIN_ERP_Q8 &&
               ctx->mic[mic_idx].tx_erp_dbm_q8 ==
                   (int16_t)WMAS_UL_PC_MIN_ERP_Q8) {
        ctx->stat_pc_sat_low++;
    }

    if (got_ta != 0u) {
        ctx->mic[mic_idx].last_ta_frame = f24;
        ctx->stat_ta_updates++;
        if (ctx->mic[mic_idx].ta_adj_dir == WMAS_UL_CMD_HOLD) {
            ctx->stat_ta_deadband_holds++;
        } else if (ctx->mic[mic_idx].ta_adj_dir == WMAS_UL_CMD_UP &&
                   prev_ta == WMAS_TA_MAX_SAMPLES &&
                   ctx->mic[mic_idx].ta_samples == WMAS_TA_MAX_SAMPLES) {
            ctx->stat_ta_sat_high++;
        } else if (ctx->mic[mic_idx].ta_adj_dir == WMAS_UL_CMD_DOWN &&
                   prev_ta == 0u &&
                   ctx->mic[mic_idx].ta_samples == 0u) {
            ctx->stat_ta_sat_low++;
        }
    }

    if (out != NULL) {
        *out = ctx->mic[mic_idx];
    }
    return WMAS_UL_OK;
}

wmas_ul_status_t wmas_ul_read_mic(wmas_ul_ctrl_if_t *ctx,
                                  uint8_t mic_idx,
                                  wmas_ul_mic_state_t *out)
{
    uint32_t pc_out = 0u;
    uint32_t ta_out = 0u;
    uint32_t sync_est = 0u;
    uint32_t sync_snr = 0u;
    wmas_ul_status_t st;

    if (ctx == NULL) {
        return WMAS_UL_ERR_NULL;
    }
    if (mic_idx >= WMAS_N_MICS) {
        return WMAS_UL_ERR_ARG;
    }
    if (ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_PC_OUT),
                         &pc_out) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_TA_OUT),
                         &ta_out) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_SYNC_EST),
                         &sync_est) != 0 ||
        ctx->io.reg_read(ctx->io.user,
                         mic_reg_addr(ctx, mic_idx, WMAS_UL_REG_SYNC_SNR),
                         &sync_snr) != 0) {
        ctx->stat_reg_errors++;
        return WMAS_UL_ERR_IO;
    }

    st = decode_mic_regs(ctx, mic_idx, pc_out, ta_out, sync_est, sync_snr,
                         &ctx->mic[mic_idx]);
    if (st != WMAS_UL_OK) {
        return st;
    }
    if (out != NULL) {
        *out = ctx->mic[mic_idx];
    }
    return WMAS_UL_OK;
}
