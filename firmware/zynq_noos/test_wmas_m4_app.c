/*
 * test_wmas_m4_app.c - Host-compiled C99 integration & fault-injection suite
 *                      for firmware/zynq_noos/.
 *
 * Build & run:
 *   gcc -std=c99 -Wall -Wextra -Werror -Wpedantic -O2 \
 *       wmas_ad936x_ctrl.c wmas_ul_ctrl_if.c wmas_mesh_host.c \
 *       wmas_m4_app.c test_wmas_m4_app.c -o test_wmas_m4_app
 *   ./test_wmas_m4_app
 */
#include "wmas_m4_app.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Behavioral mock platform (AD936x + ul_ctrl_sync_top + nRF52840)     */
/* ------------------------------------------------------------------ */
#define MOCK_TX_LOG_CAP 64u
#define MOCK_EVT_CAP    128u

typedef struct {
    int16_t  erp_q8;
    int16_t  rx_pwr_q8;
    uint8_t  tpc_cmd;
    uint8_t  ta_samples;
    uint8_t  ta_adj_dir;
    int8_t   timing_err;
    uint8_t  est_ta;
    int16_t  tau_q106;
    int16_t  cfo_q15;
    int16_t  snr_q88;
    uint32_t status;
} mock_ul_mic_t;

typedef struct {
    size_t   len;
    uint8_t  data[WMAS_MESH_MAX_FRAME_BYTES];
    uint32_t frame_count;
    uint16_t sample_idx;
} mock_tx_rec_t;

typedef struct {
    /* Clock / TDD counters */
    uint32_t now_us;
    uint32_t frame_count;
    uint16_t sample_idx;

    /* AD936x mock & fault injection */
    uint32_t boot_cal_calls;
    uint32_t fl_store_calls;
    uint32_t fl_recall_calls;
    uint32_t set_lo_calls;
    uint32_t last_lo_vco_cal;
    uint64_t last_lo_freq_hz;
    uint32_t temp_refresh_calls;
    uint32_t switch_calls;
    uint8_t  pa_en;
    uint8_t  lna_en;
    uint8_t  muted;
    uint32_t inject_relock_us;
    uint32_t inject_r2_recall_us;
    uint32_t inject_r3_tune_us;
    int      inject_rf_hw_err;
    uint8_t  pa_lna_violation;

    /* ul_ctrl_sync_top behavioral register mock */
    mock_ul_mic_t ul_mics[WMAS_N_MICS];
    int           inject_ul_io_err;
    int           inject_ul_reserved_cmd;
    int           inject_ul_timeout;

    /* nRF52840 + coex pin mock */
    int           coex_pin_override; /* -1 = follow sw mirror, 0 = blank, 1 = en */
    int           inject_mesh_tx_err;
    uint8_t       coex_violation;
    uint8_t       crc_violation;
    uint32_t      tx_count;
    mock_tx_rec_t tx_log[MOCK_TX_LOG_CAP];

    /* Event capture */
    uint32_t        evt_count;
    wmas_m4_event_t evts[MOCK_EVT_CAP];
} mock_plat_t;

static void mock_reset(mock_plat_t *m)
{
    uint8_t i;
    memset(m, 0, sizeof(*m));
    m->coex_pin_override = -1;
    m->inject_relock_us = 18u;
    m->inject_r2_recall_us = 90u;
    m->inject_r3_tune_us = 480u;
    for (i = 0u; i < WMAS_N_MICS; i++) {
        m->ul_mics[i].erp_q8 = (int16_t)WMAS_UL_PC_MAX_ERP_Q8;
    }
}

static uint32_t mock_now_us(void *user)
{
    return ((const mock_plat_t *)user)->now_us;
}

static uint32_t mock_frame_count(void *user)
{
    return ((const mock_plat_t *)user)->frame_count;
}

static uint16_t mock_sample_idx(void *user)
{
    return ((const mock_plat_t *)user)->sample_idx;
}

static int mock_boot_cal(void *user)
{
    mock_plat_t *m = (mock_plat_t *)user;
    if (m->inject_rf_hw_err != 0) {
        return -1;
    }
    m->boot_cal_calls++;
    return 0;
}

static int mock_fl_store(void *user, uint8_t profile_id, uint64_t freq_hz)
{
    mock_plat_t *m = (mock_plat_t *)user;
    (void)profile_id;
    if (m->inject_rf_hw_err != 0) {
        return -1;
    }
    m->fl_store_calls++;
    m->last_lo_freq_hz = freq_hz;
    return 0;
}

static int mock_fl_recall(void *user, uint8_t profile_id, uint8_t is_tx,
                          uint32_t *elapsed_us_out)
{
    mock_plat_t *m = (mock_plat_t *)user;
    (void)profile_id;
    (void)is_tx;
    if (m->inject_rf_hw_err != 0) {
        return -1;
    }
    m->fl_recall_calls++;
    *elapsed_us_out = (m->muted != 0u) ? m->inject_r2_recall_us
                                        : m->inject_relock_us;
    return 0;
}

static int mock_set_lo(void *user, uint64_t freq_hz, uint8_t run_vco_cal,
                       uint32_t *elapsed_us_out)
{
    mock_plat_t *m = (mock_plat_t *)user;
    if (m->inject_rf_hw_err != 0) {
        return -1;
    }
    m->set_lo_calls++;
    m->last_lo_freq_hz = freq_hz;
    m->last_lo_vco_cal = run_vco_cal;
    *elapsed_us_out = m->inject_r3_tune_us;
    return 0;
}

static int mock_switch(void *user, wmas_tdd_dir_t dir,
                       uint8_t pa_en, uint8_t lna_en)
{
    mock_plat_t *m = (mock_plat_t *)user;
    (void)dir;
    if (pa_en != 0u && lna_en != 0u) {
        m->pa_lna_violation = 1u;
        return -1;
    }
    m->switch_calls++;
    m->pa_en = pa_en;
    m->lna_en = lna_en;
    return 0;
}

static int mock_mute(void *user, uint8_t muted)
{
    ((mock_plat_t *)user)->muted = muted;
    return 0;
}

static int mock_temp_refresh(void *user)
{
    ((mock_plat_t *)user)->temp_refresh_calls++;
    return 0;
}

static int mock_ul_read(void *user, uint32_t offset, uint32_t *val_out)
{
    mock_plat_t *m = (mock_plat_t *)user;
    uint8_t mic = (uint8_t)(offset / WMAS_UL_REG_BANK_STRIDE);
    uint32_t reg = offset % WMAS_UL_REG_BANK_STRIDE;
    const mock_ul_mic_t *u;

    if (m->inject_ul_io_err != 0 || mic >= WMAS_N_MICS) {
        return -1;
    }
    u = &m->ul_mics[mic];
    switch (reg) {
    case WMAS_UL_REG_STATUS:
        *val_out = (m->inject_ul_timeout != 0) ? 0u : u->status;
        return 0;
    case WMAS_UL_REG_PC_OUT: {
        uint32_t cmd = (m->inject_ul_reserved_cmd != 0) ? WMAS_UL_CMD_RESERVED
                                                        : (uint32_t)u->tpc_cmd;
        *val_out = (cmd & 0x03u) |
                   (((uint32_t)(uint16_t)u->erp_q8) << 8);
        return 0;
    }
    case WMAS_UL_REG_TA_OUT:
        *val_out = ((uint32_t)(u->ta_samples & 0x07u)) |
                   (((uint32_t)(u->ta_adj_dir & 0x03u)) << 3) |
                   (((uint32_t)(uint8_t)u->timing_err) << 8) |
                   (((uint32_t)(u->est_ta & 0x0Fu)) << 16);
        return 0;
    case WMAS_UL_REG_SYNC_EST:
        *val_out = ((uint32_t)(uint16_t)u->tau_q106) |
                   (((uint32_t)(uint16_t)u->cfo_q15) << 16);
        return 0;
    case WMAS_UL_REG_SYNC_SNR:
        *val_out = (uint32_t)(uint16_t)u->snr_q88;
        return 0;
    default:
        *val_out = 0u;
        return 0;
    }
}

static int mock_ul_write(void *user, uint32_t offset, uint32_t val)
{
    mock_plat_t *m = (mock_plat_t *)user;
    uint8_t mic = (uint8_t)(offset / WMAS_UL_REG_BANK_STRIDE);
    uint32_t reg = offset % WMAS_UL_REG_BANK_STRIDE;
    mock_ul_mic_t *u;

    if (m->inject_ul_io_err != 0 || mic >= WMAS_N_MICS) {
        return -1;
    }
    u = &m->ul_mics[mic];
    if (reg == WMAS_UL_REG_RX_POWER_Q8) {
        uint16_t raw = (uint16_t)(val & 0xFFFFu);
        u->rx_pwr_q8 = (raw >= 0x8000u) ? (int16_t)((int32_t)raw - 0x10000)
                                        : (int16_t)raw;
        return 0;
    }
    if (reg == WMAS_UL_REG_CTRL) {
        u->status = 0u;
        if ((val & WMAS_UL_CTRL_PC_VALID) != 0u) {
            uint8_t rst = (uint8_t)((val & WMAS_UL_CTRL_RESET_ERP) != 0u);
            wmas_ul_pc_step_q8(u->erp_q8, u->rx_pwr_q8, rst,
                               &u->tpc_cmd, &u->erp_q8);
            u->status |= WMAS_UL_ST_PC_OUT_VALID;
        }
        if ((val & (WMAS_UL_CTRL_TA_OVR_EN | WMAS_UL_CTRL_TA_OVR_VALID)) ==
            (WMAS_UL_CTRL_TA_OVR_EN | WMAS_UL_CTRL_TA_OVR_VALID)) {
            uint8_t raw = (uint8_t)((val & WMAS_UL_CTRL_TA_ERR_OVR_MASK) >>
                                    WMAS_UL_CTRL_TA_ERR_OVR_POS);
            int8_t err = (raw >= 0x80u) ? (int8_t)((int16_t)raw - 0x100)
                                        : (int8_t)raw;
            u->timing_err = err;
            wmas_ul_ta_step(u->ta_samples, err, &u->ta_adj_dir, &u->ta_samples);
            u->status |= WMAS_UL_ST_TA_OUT_VALID;
        }
        return 0;
    }
    return 0;
}

static int mock_coex_pin(void *user)
{
    const mock_plat_t *m = (const mock_plat_t *)user;
    if (m->coex_pin_override >= 0) {
        return m->coex_pin_override;
    }
    return wmas_coex_mesh_tx_enable(m->sample_idx, WMAS_COEX_DEV_BASE, 0u);
}

static int mock_mesh_tx(void *user, const uint8_t *frame, size_t len,
                        uint32_t frame_count, uint16_t sample_idx)
{
    mock_plat_t *m = (mock_plat_t *)user;
    if (m->inject_mesh_tx_err != 0) {
        return -1;
    }
    if (wmas_coex_mesh_tx_enable(sample_idx, WMAS_COEX_DEV_BASE, 0u) == 0 ||
        mock_coex_pin(m) == 0) {
        m->coex_violation = 1u;
    }
    if (wmas_mesh_crc_verify(frame, len) == 0) {
        m->crc_violation = 1u;
    }
    if (m->tx_count < MOCK_TX_LOG_CAP) {
        mock_tx_rec_t *r = &m->tx_log[m->tx_count];
        r->len = len;
        memcpy(r->data, frame, len);
        r->frame_count = frame_count;
        r->sample_idx = sample_idx;
    }
    m->tx_count++;
    return 0;
}

static void mock_on_event(void *user, const wmas_m4_event_t *evt)
{
    mock_plat_t *m = (mock_plat_t *)user;
    if (m->evt_count < MOCK_EVT_CAP) {
        m->evts[m->evt_count] = *evt;
    }
    m->evt_count++;
}

static void make_platform(mock_plat_t *m, wmas_m4_platform_t *p)
{
    memset(p, 0, sizeof(*p));
    p->user = m;
    p->now_us = mock_now_us;
    p->read_frame_count = mock_frame_count;
    p->read_sample_idx = mock_sample_idx;
    p->rf_hal.user = m;
    p->rf_hal.boot_cal = mock_boot_cal;
    p->rf_hal.fastlock_store = mock_fl_store;
    p->rf_hal.fastlock_recall = mock_fl_recall;
    p->rf_hal.set_lo_freq = mock_set_lo;
    p->rf_hal.rf_switch_set = mock_switch;
    p->rf_hal.set_mute = mock_mute;
    p->rf_hal.temp_refresh = mock_temp_refresh;
    p->ul_io.user = m;
    p->ul_io.reg_read = mock_ul_read;
    p->ul_io.reg_write = mock_ul_write;
    p->mesh_io.user = m;
    p->mesh_io.tx_frame = mock_mesh_tx;
    p->mesh_io.read_coex_tx_enable = mock_coex_pin;
}

static void init_booted_app(wmas_m4_app_t *app, mock_plat_t *m,
                            uint8_t init_epoch, uint8_t init_map)
{
    wmas_m4_config_t cfg;
    wmas_m4_platform_t plat;

    mock_reset(m);
    wmas_m4_config_default(&cfg);
    cfg.mesh_cfg.initial_epoch = init_epoch;
    cfg.mesh_cfg.initial_map_id = init_map;
    make_platform(m, &plat);

    assert(wmas_m4_init(app, &cfg, &plat, mock_on_event, m) == WMAS_M4_OK);
    assert(wmas_m4_boot(app) == WMAS_M4_OK);
    assert(wmas_m4_bind_map_profile(app, 7u, 1u, 658000000ULL) == WMAS_M4_OK);
    assert(wmas_m4_bind_map_profile(app, 2u, 2u, 666000000ULL) == WMAS_M4_OK);
    assert(wmas_m4_bind_map_profile(app, 6u, 3u, 674000000ULL) == WMAS_M4_OK);
}

static int find_tx_type(const mock_plat_t *m, uint8_t msg_type,
                        mock_tx_rec_t *out)
{
    uint32_t i;
    uint32_t lim = (m->tx_count < MOCK_TX_LOG_CAP) ? m->tx_count
                                                   : MOCK_TX_LOG_CAP;
    for (i = 0u; i < lim; i++) {
        if (m->tx_log[i].len > 0u && m->tx_log[i].data[0] == msg_type) {
            if (out != NULL) {
                *out = m->tx_log[i];
            }
            return 1;
        }
    }
    return 0;
}

static uint16_t get_be16_t(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* ------------------------------------------------------------------ */
/* Test 1: CRC-16, tdd_phase, and exhaustive coex_gating sweep         */
/* ------------------------------------------------------------------ */
static void test_crc16_and_coex_boundaries(void)
{
    uint16_t s;
    uint8_t buf[WMAS_MESH_LEN_KEEPALIVE];
    size_t len;

    assert(wmas_crc16_self_check() == 1);
    len = wmas_mesh_pack_keepalive(buf, 3u, 7u, 0x1234u);
    assert(len == WMAS_MESH_LEN_KEEPALIVE);
    assert(wmas_mesh_crc_verify(buf, len) == 1);
    buf[2] ^= 0x01u;
    assert(wmas_mesh_crc_verify(buf, len) == 0);

    /* Exhaustive 4800-sample sweep matching coex_gating.py & tdd_timing_gen.sv */
    for (s = 0u; s < WMAS_SUPERFRAME_SAMPLES; s++) {
        uint8_t ph = wmas_tdd_phase_from_sample(s);
        int bp = wmas_coex_mesh_tx_enable(s, WMAS_COEX_DEV_BELTPACK, 0u);
        int mic = wmas_coex_mesh_tx_enable(s, WMAS_COEX_DEV_MIC, 0u);
        int mic_ext = wmas_coex_mesh_tx_enable(s, WMAS_COEX_DEV_MIC, 1u);
        int base = wmas_coex_mesh_tx_enable(s, WMAS_COEX_DEV_BASE, 0u);

        if (s <= 275u) {
            assert(ph == 0u);
        } else if (s <= 2483u) {
            assert(ph >= 1u && ph <= 8u);
        } else if (s <= 2813u) {
            assert(ph == 9u);
        } else if (s <= 3089u) {
            assert(ph == 10u);
        } else if (s <= 4469u) {
            assert(ph >= 11u && ph <= 15u);
        } else {
            assert(ph == 9u);
        }

        assert(bp == ((s >= 2484u && s <= 4797u) ? 1 : 0));
        assert(mic == ((s >= 276u && s <= 4797u) ? 1 : 0));
        assert(mic_ext == bp);
        assert(base == ((s <= 2811u || s >= 4470u) ? 1 : 0));
    }
    assert(wmas_coex_mesh_tx_enable(4800u, WMAS_COEX_DEV_BASE, 0u) == 0);
}

/* ------------------------------------------------------------------ */
/* Test 2: Regime 1 TDD turnaround, relock <= 25 us, break refresh     */
/* ------------------------------------------------------------------ */
static void test_regime1_turnaround_and_overrun(void)
{
    mock_plat_t m;
    wmas_m4_platform_t p;
    wmas_ad936x_config_t cfg;
    wmas_ad936x_ctrl_t rf;
    wmas_ad936x_status_t st;

    mock_reset(&m);
    make_platform(&m, &p);
    wmas_ad936x_config_default(&cfg);

    assert(wmas_ad936x_init(&rf, &cfg, &p.rf_hal, NULL, NULL) ==
           WMAS_AD936X_OK);
    /* Must boot-cal before switching */
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 0u, 0u) ==
           WMAS_AD936X_ERR_NOT_READY);
    assert(wmas_ad936x_boot_cal(&rf, 0u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_store_profile(&rf, 0u, 650000000ULL, 0u) ==
           WMAS_AD936X_OK);

    /* Full TDD cycle: DL -> Guard1 (relock 18 us <= 25 us) -> UL -> Guard2 */
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_DATA_LAST, 1u,
                                    10u) == WMAS_AD936X_OK);
    assert(m.pa_en == 1u && m.lna_en == 0u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_GUARD, 1u, 258u) ==
           WMAS_AD936X_OK);
    assert(m.pa_en == 0u && m.lna_en == 0u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_UL_SYNC, 1u, 293u) ==
           WMAS_AD936X_OK);
    assert(m.pa_en == 0u && m.lna_en == 1u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_UL_DATA_LAST, 1u,
                                    440u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_GUARD, 1u, 466u) ==
           WMAS_AD936X_OK);
    assert(rf.stat_turnarounds == 2u);
    assert(rf.stat_relock_overruns == 0u);
    assert(rf.stat_max_relock_us == 18u);

    /* VCO cal / temp refresh strictly deferred outside break */
    assert(wmas_ad936x_store_profile(&rf, 1u, 666000000ULL, 2u) ==
           WMAS_AD936X_ERR_BUSY);
    assert(wmas_ad936x_request_temp_refresh(&rf, 2u) == WMAS_AD936X_OK);
    assert(m.temp_refresh_calls == 0u);
    assert(rf.stat_temp_refresh_deferred == 1u);
    assert(wmas_ad936x_enter_break(&rf, 3u) == WMAS_AD936X_OK);
    assert(m.temp_refresh_calls == 1u);
    assert(wmas_ad936x_exit_break(&rf) == WMAS_AD936X_OK);

    /* Inject slow relock 26 us > 25 us turnaround_relock_us -> ERR_TIMING */
    m.inject_relock_us = WMAS_TURNAROUND_RELOCK_US + 1u;
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_DATA_LAST, 4u,
                                    500u) == WMAS_AD936X_OK);
    st = wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_GUARD, 4u, 758u);
    assert(st == WMAS_AD936X_ERR_TIMING);
    assert(rf.stat_relock_overruns == 1u);
    assert(m.pa_lna_violation == 0u);

    /* Base dual-synth TDD option skips VCO relock calls completely */
    cfg.dual_synth_tdd = 1u;
    assert(wmas_ad936x_init(&rf, &cfg, &p.rf_hal, NULL, NULL) ==
           WMAS_AD936X_OK);
    assert(wmas_ad936x_boot_cal(&rf, 0u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_store_profile(&rf, 0u, 650000000ULL, 0u) ==
           WMAS_AD936X_OK);
    m.fl_recall_calls = 0u;
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_DATA_LAST, 1u,
                                    10u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_GUARD, 1u, 258u) ==
           WMAS_AD936X_OK);
    assert(m.fl_recall_calls == 0u);
    assert(rf.stat_relock_overruns == 0u);
}

/* ------------------------------------------------------------------ */
/* Test 3: Regime 2 planned hop & Regime 3 emergency unstored tune     */
/* ------------------------------------------------------------------ */
static void test_regime2_and_regime3_transitions(void)
{
    mock_plat_t m;
    wmas_m4_platform_t p;
    wmas_ad936x_ctrl_t rf;

    mock_reset(&m);
    make_platform(&m, &p);
    assert(wmas_ad936x_init(&rf, NULL, &p.rf_hal, NULL, NULL) ==
           WMAS_AD936X_OK);
    assert(wmas_ad936x_boot_cal(&rf, 0u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_store_profile(&rf, 0u, 650000000ULL, 0u) ==
           WMAS_AD936X_OK);
    assert(wmas_ad936x_store_profile(&rf, 2u, 666000000ULL, 0u) ==
           WMAS_AD936X_OK);

    /* Regime 2: stored profile recall at exact target frame 150 */
    assert(wmas_ad936x_schedule_planned_hop(&rf, 2u, 150u) == WMAS_AD936X_OK);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 149u, 0u) ==
           WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_1_STEADY_TDD);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 150u, 500u) ==
           WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_2_PLANNED_HOP);
    assert(m.muted == 1u);
    /* Fade-down (1250 us) -> Fast Lock recall -> Fade-up (1250 us) -> R1 */
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 153u, 1750u) ==
           WMAS_AD936X_OK);
    assert(rf.active_profile == 2u);
    assert(rf.active_freq_hz == 666000000ULL);
    assert(m.muted == 0u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 156u, 3000u) ==
           WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_1_STEADY_TDD);
    assert(rf.stat_r2_hops == 1u);
    assert(rf.stat_r2_budget_warn == 0u);

    /* Regime 3: emergency unstored tune with 3 ms deliberate mute + cache */
    assert(wmas_ad936x_trigger_emergency_hop(&rf, 682000000ULL, 5, 200u,
                                             10000u) == WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_3_EMERGENCY_HOP);
    assert(m.muted == 1u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 201u,
                                    10500u) == WMAS_AD936X_OK);
    assert(m.set_lo_calls == 1u && m.last_lo_vco_cal == 1u);
    assert(rf.active_freq_hz == 682000000ULL);
    assert(rf.profiles[5].valid == 1u);
    assert(rf.active_profile == 5u);
    assert(m.muted == 1u);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 205u,
                                    12999u) == WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_3_EMERGENCY_HOP);
    assert(wmas_ad936x_on_tdd_phase(&rf, WMAS_TDD_PHASE_DL_SYNC, 206u,
                                    13000u) == WMAS_AD936X_OK);
    assert(rf.regime == WMAS_REGIME_1_STEADY_TDD);
    assert(m.muted == 0u);
    assert(rf.stat_r3_hops == 1u);
}

/* ------------------------------------------------------------------ */
/* Test 4: UL PC/TA deadband, saturation, W1 rounding, slew, faults    */
/* ------------------------------------------------------------------ */
static void test_ul_pc_and_ta_edges(void)
{
    mock_plat_t m;
    wmas_ul_io_t io;
    wmas_ul_config_t cfg;
    wmas_ul_ctrl_if_t ul;
    wmas_ul_cmd_in_t in;
    wmas_ul_mic_state_t out;
    int i;

    mock_reset(&m);
    io.user = &m;
    io.reg_read = mock_ul_read;
    io.reg_write = mock_ul_write;

    /* Reject update interval yielding < 20 dB/s D4 slew rate */
    wmas_ul_config_default(&cfg);
    cfg.pc_update_interval_frames = 101u;
    assert(wmas_ul_init(&ul, &cfg, &io) == WMAS_UL_ERR_SLEW_RATE);
    assert(wmas_ul_pc_slew_db_per_s(100u) == 20u);
    assert(wmas_ul_pc_slew_db_per_s(1u) == 2000u);

    cfg.pc_update_interval_frames = 1u;
    assert(wmas_ul_init(&ul, &cfg, &io) == WMAS_UL_OK);

    /* W1 Q10.6 half-away-from-zero rounding & sat8 */
    assert(wmas_ul_ta_round_q106(0) == 0);
    assert(wmas_ul_ta_round_q106(31) == 0);
    assert(wmas_ul_ta_round_q106(32) == 1);
    assert(wmas_ul_ta_round_q106(-31) == 0);
    assert(wmas_ul_ta_round_q106(-32) == -1);
    assert(wmas_ul_ta_round_q106(96) == 2);
    assert(wmas_ul_ta_round_q106(-96) == -2);
    assert(wmas_ul_ta_round_q106(32767) == 127);
    assert(wmas_ul_ta_round_q106(-32768) == -128);

    /* Distance-to-TA covers >= 50 m nominal and >= 30 m fallback */
    assert(wmas_ul_ta_from_distance_mm(0u) == 0u);
    assert(wmas_ul_ta_from_distance_mm(30000u) == 2u);
    assert(wmas_ul_ta_from_distance_mm(50000u) == 3u);
    assert(wmas_ul_ta_from_distance_mm(109300u) == 7u);
    assert(wmas_ul_ta_from_distance_mm(200000u) == 7u);

    /* PC inclusive deadband boundaries: -54.0 dBm and -56.0 dBm hold */
    memset(&in, 0, sizeof(in));
    in.rx_power_q8 = (int16_t)(-54 * 256);
    assert(wmas_ul_step_mic(&ul, 0u, &in, 1u, &out) == WMAS_UL_OK);
    assert(out.tpc_cmd == WMAS_UL_CMD_HOLD);
    assert(out.tx_erp_dbm_q8 == (int16_t)WMAS_UL_PC_MAX_ERP_Q8);

    in.rx_power_q8 = (int16_t)(-56 * 256);
    assert(wmas_ul_step_mic(&ul, 0u, &in, 2u, &out) == WMAS_UL_OK);
    assert(out.tpc_cmd == WMAS_UL_CMD_HOLD);

    /* High rail saturation (P2 pre-clamp cmd = UP, ERP pinned at +11 dBm) */
    in.rx_power_q8 = (int16_t)(-56 * 256 - 1);
    assert(wmas_ul_step_mic(&ul, 0u, &in, 3u, &out) == WMAS_UL_OK);
    assert(out.tpc_cmd == WMAS_UL_CMD_UP);
    assert(out.tx_erp_dbm_q8 == (int16_t)WMAS_UL_PC_MAX_ERP_Q8);
    assert(ul.stat_pc_sat_high == 1u);

    /* Ramp down 30 dB to -19 dBm + one extra step to prove low saturation */
    in.rx_power_q8 = (int16_t)(-54 * 256 + 1);
    for (i = 0; i < 31; i++) {
        assert(wmas_ul_step_mic(&ul, 0u, &in, (uint32_t)(4 + i), &out) ==
               WMAS_UL_OK);
    }
    assert(out.tx_erp_dbm_q8 == (int16_t)WMAS_UL_PC_MIN_ERP_Q8);
    assert(out.tpc_cmd == WMAS_UL_CMD_DOWN);
    assert(ul.stat_pc_sat_low == 1u);

    /* reset_erp forces +11 dBm and hold (P3) */
    in.reset_erp = 1u;
    assert(wmas_ul_step_mic(&ul, 0u, &in, 40u, &out) == WMAS_UL_OK);
    assert(out.tx_erp_dbm_q8 == (int16_t)WMAS_UL_PC_MAX_ERP_Q8);
    assert(out.tpc_cmd == WMAS_UL_CMD_HOLD);

    /* TA deadband (-1, 0, +1 hold) + saturation at 7 and 0 (T2/T3) */
    in.reset_erp = 0u;
    in.rx_power_q8 = (int16_t)WMAS_UL_PC_TARGET_Q8;
    in.ta_ovr_en = 1u;
    in.ta_ovr_valid = 1u;
    in.ta_err_ovr = 1;
    assert(wmas_ul_step_mic(&ul, 1u, &in, 50u, &out) == WMAS_UL_OK);
    assert(out.ta_adj_dir == WMAS_UL_CMD_HOLD && out.ta_samples == 0u);
    in.ta_err_ovr = -1;
    assert(wmas_ul_step_mic(&ul, 1u, &in, 51u, &out) == WMAS_UL_OK);
    assert(out.ta_adj_dir == WMAS_UL_CMD_HOLD && out.ta_samples == 0u);
    in.ta_err_ovr = -3;
    assert(wmas_ul_step_mic(&ul, 1u, &in, 52u, &out) == WMAS_UL_OK);
    assert(out.ta_adj_dir == WMAS_UL_CMD_DOWN && out.ta_samples == 0u);
    assert(ul.stat_ta_sat_low == 1u);

    in.ta_err_ovr = 4;
    for (i = 0; i < 8; i++) {
        assert(wmas_ul_step_mic(&ul, 1u, &in, (uint32_t)(53 + i), &out) ==
               WMAS_UL_OK);
    }
    assert(out.ta_samples == 7u && out.ta_adj_dir == WMAS_UL_CMD_UP);
    assert(ul.stat_ta_sat_high == 1u);

    /* Fault injection: reserved tpc_cmd 2'b10, timeout, IO error */
    m.inject_ul_reserved_cmd = 1;
    assert(wmas_ul_step_mic(&ul, 0u, &in, 70u, &out) == WMAS_UL_ERR_BAD_CMD);
    m.inject_ul_reserved_cmd = 0;
    m.inject_ul_timeout = 1;
    assert(wmas_ul_step_mic(&ul, 0u, &in, 71u, &out) == WMAS_UL_ERR_TIMEOUT);
    m.inject_ul_timeout = 0;
    m.inject_ul_io_err = 1;
    assert(wmas_ul_step_mic(&ul, 0u, &in, 72u, &out) == WMAS_UL_ERR_IO);
}

/* ------------------------------------------------------------------ */
/* Test 5: D7 100-frame preload, 24-bit wrap, ARQ, coex gating         */
/* ------------------------------------------------------------------ */
static void test_d7_preload_coex_and_wraparound(void)
{
    mock_plat_t m;
    wmas_m4_platform_t p;
    wmas_mesh_host_t mesh;
    mock_tx_rec_t rec;
    uint8_t ack_buf[WMAS_MESH_LEN_ACK];
    uint16_t seq;
    uint32_t f;
    uint32_t base_f = 0xFFFFF0u; /* wraps across 0xFFFFFF -> 0x000000 */
    uint32_t target_f = wmas_frame24_add(base_f, 150u);
    uint8_t n;

    mock_reset(&m);
    make_platform(&m, &p);
    assert(wmas_mesh_init(&mesh, NULL, &p.mesh_io, NULL, NULL) == WMAS_MESH_OK);

    /* D7 lead enforcement: 99 rejected, 4096 rejected, 100 accepted */
    assert(wmas_mesh_schedule_hop(&mesh, 1u, 2u,
                                  wmas_frame24_add(base_f, 99u), base_f) ==
           WMAS_MESH_ERR_LEAD_TIME);
    assert(wmas_mesh_schedule_hop(&mesh, 1u, 2u,
                                  wmas_frame24_add(base_f, 4096u), base_f) ==
           WMAS_MESH_ERR_ARG);
    assert(wmas_mesh_schedule_hop(&mesh, 1u, 2u,
                                  wmas_frame24_add(base_f, 100u), base_f) ==
           WMAS_MESH_OK);

    /* Now schedule wraparound hop 150 frames ahead (releases at +10 frames) */
    assert(wmas_mesh_schedule_hop(&mesh, 2u, 6u, target_f, base_f) ==
           WMAS_MESH_OK);

    /* Blanked UL sample (2812 = 2-sample setup margin): TX must defer */
    m.sample_idx = 2812u;
    wmas_mesh_tick(&mesh, base_f, m.sample_idx, 0u);
    assert(m.tx_count == 0u);
    assert(mesh.stat_coex_deferred >= 1u);

    /* Hardware pin override = 0 also blocks TX even at DL sample 0 */
    m.sample_idx = 0u;
    m.coex_pin_override = 0;
    wmas_mesh_tick(&mesh, base_f, m.sample_idx, 0u);
    assert(m.tx_count == 0u);
    m.coex_pin_override = -1;

    /* Advance to release frame (+10) -> HOP_ANNOUNCE transmitted with CRC */
    for (f = 0u; f <= 12u; f++) {
        wmas_mesh_tick(&mesh, wmas_frame24_add(base_f, f), 100u, f * 500u);
    }
    assert(find_tx_type(&m, WMAS_MESH_MSG_HOP_ANNOUNCE, &rec) == 1);
    assert(m.coex_violation == 0u && m.crc_violation == 0u);
    seq = get_be16_t(&rec.data[4]);

    /* All 16 endpoints ACK at +20 (130 frames lead >= 100 -> preload_ok!) */
    wmas_mesh_pack_ack(ack_buf, seq);
    for (n = 0u; n < WMAS_MESH_MAX_NODES; n++) {
        assert(wmas_mesh_rx_from(&mesh, n, ack_buf, sizeof(ack_buf),
                                 wmas_frame24_add(base_f, 20u)) ==
               WMAS_MESH_OK);
    }
    assert(mesh.stat_d7_preload_ok == 1u);
    assert(mesh.stat_d7_preload_late == 0u);

    /* Hop executes at exact target_f after 24-bit wraparound, not before */
    {
        uint8_t ka_buf[WMAS_MESH_LEN_KEEPALIVE];
        wmas_mesh_pack_keepalive(ka_buf, 0u, 0u, 99u);
        for (f = 21u; f < 150u; f++) {
            uint32_t cf = wmas_frame24_add(base_f, f);
            if ((f % 10u) == 0u) {
                assert(wmas_mesh_rx_from(&mesh, 0u, ka_buf, sizeof(ka_buf),
                                         cf) == WMAS_MESH_OK);
            }
            wmas_mesh_tick(&mesh, cf, 100u, f * 500u);
            assert(mesh.active_map_id == 0u);
        }
    }
    wmas_mesh_tick(&mesh, target_f, 100u, 75000u);
    assert(mesh.active_map_id == 6u && mesh.epoch == 2u);
    assert(mesh.stat_hop_activated == 1u);

    /* Verify late ACK (< 100 frames lead) increments stat_d7_preload_late */
    base_f = target_f;
    target_f = wmas_frame24_add(base_f, 120u);
    mesh.cooldown_active = 0u;
    assert(wmas_mesh_schedule_hop(&mesh, 3u, 7u, target_f, base_f) ==
           WMAS_MESH_OK);
    wmas_mesh_tick(&mesh, base_f, 100u, 80000u);
    wmas_mesh_pack_ack(ack_buf, mesh.pending.seq);
    assert(wmas_mesh_rx(&mesh, ack_buf, sizeof(ack_buf),
                        wmas_frame24_add(base_f, 25u)) == WMAS_MESH_OK);
    assert(mesh.stat_d7_preload_late == 1u);

    /* ARQ exhaustion without ACKs (keepalives keep link alive while hop ACKs drop) */
    {
        uint8_t ka_buf[WMAS_MESH_LEN_KEEPALIVE];
        wmas_mesh_pack_keepalive(ka_buf, 2u, 6u, 100u);
        mesh.pending.active = 0u;
        base_f = wmas_frame24_add(target_f, 10u);
        target_f = wmas_frame24_add(base_f, 120u);
        assert(wmas_mesh_rx_from(&mesh, 0u, ka_buf, sizeof(ka_buf), base_f) ==
               WMAS_MESH_OK);
        assert(wmas_mesh_schedule_hop(&mesh, 4u, 2u, target_f, base_f) ==
               WMAS_MESH_OK);
        for (f = 0u; f < 40u; f++) {
            uint32_t cf = wmas_frame24_add(base_f, f);
            if ((f % 10u) == 0u) {
                assert(wmas_mesh_rx_from(&mesh, 0u, ka_buf, sizeof(ka_buf),
                                         cf) == WMAS_MESH_OK);
            }
            wmas_mesh_tick(&mesh, cf, 100u, f * 500u);
        }
        assert(mesh.stat_arq_exhausted == 1u);
    }
}

/* ------------------------------------------------------------------ */
/* Test 6: Missed heartbeats -> Map 0 fallback -> rendezvous recovery  */
/* ------------------------------------------------------------------ */
static void test_missed_hb_map0_fallback_and_rendezvous(void)
{
    mock_plat_t m;
    wmas_m4_app_t app;
    uint8_t ka[WMAS_MESH_LEN_KEEPALIVE];
    uint8_t ann[WMAS_MESH_LEN_HOP_ANNOUNCE];
    uint8_t resp[WMAS_MESH_LEN_STATE_RESP];
    uint8_t req[WMAS_MESH_LEN_STATE_REQ];
    mock_tx_rec_t rec;
    uint32_t f;

    init_booted_app(&app, &m, 3u, 7u);
    app.rf.active_profile = 1u;
    app.rf.active_freq_hz = 658000000ULL;

    /* Nominal keepalive establishes liveness */
    wmas_mesh_pack_keepalive(ka, 3u, 7u, 1u);
    m.frame_count = 10u;
    m.sample_idx = 0u;
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ka, sizeof(ka)) == WMAS_M4_OK);
    wmas_m4_tick(&app);
    assert(app.mesh.state == WMAS_MESH_STATE_SYNC);
    assert(app.mesh.active_map_id == 7u);

    /* Drop heartbeats for > loss_timeout_frames (20) -> Map 0 fallback */
    for (f = 11u; f <= 31u; f++) {
        m.frame_count = f;
        m.now_us = f * 500u;
        m.sample_idx = 0u;
        wmas_m4_tick(&app);
    }
    assert(app.mesh.state == WMAS_MESH_STATE_MAP0_FALLBACK);
    assert(app.mesh.active_map_id == WMAS_CTRL_DEFAULT_MAP_ID);
    assert(app.stat_map0_rf_fallbacks == 1u);
    assert(app.rf.regime == WMAS_REGIME_2_PLANNED_HOP);

    /* Complete RF fallback micro-fade onto Map 0 slot 0 */
    m.now_us += 1250u;
    wmas_m4_tick(&app);
    assert(app.rf.active_profile == 0u);
    m.now_us += 1250u;
    wmas_m4_tick(&app);
    assert(app.rf.regime == WMAS_REGIME_1_STEADY_TDD);

    /* Keepalive and HOP_ANNOUNCE MUST NOT exit Map 0 fallback (D sec 6) */
    m.frame_count = 40u;
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ka, sizeof(ka)) == WMAS_M4_OK);
    wmas_mesh_pack_hop_announce(ann, 2u, 4u, 4u, 2u, 100u, 140u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ann, sizeof(ann)) == WMAS_M4_OK);
    assert(app.mesh.state == WMAS_MESH_STATE_MAP0_FALLBACK);
    assert(app.mesh.stat_announce_ignored_map0 == 1u);

    /* Late STATE_RESP (< 4 frames lead) re-syncs epoch/map but defers hop */
    m.frame_count = 50u;
    wmas_mesh_pack_state_resp(resp, 3u, 7u, 4u, 2u, 2u, 52u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, resp, sizeof(resp)) == WMAS_M4_OK);
    assert(app.mesh.state == WMAS_MESH_STATE_SYNC);
    assert(app.mesh.stat_rv_resp_deferrals == 1u);
    /* Hold Map 0 until dwell expires (31 + 100 = 131) */
    assert(app.mesh.active_map_id == WMAS_CTRL_DEFAULT_MAP_ID);

    /* Valid STATE_RESP schedules frame-exact activation at frame 200 */
    m.frame_count = 60u;
    wmas_mesh_pack_state_resp(resp, 3u, 7u, 4u, 2u, 140u, 200u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, resp, sizeof(resp)) == WMAS_M4_OK);
    for (f = 61u; f <= 130u; f++) {
        m.frame_count = f;
        m.now_us = f * 500u;
        if ((f % 10u) == 0u) {
            assert(wmas_m4_rx_mesh_frame(&app, 0u, ka, sizeof(ka)) ==
                   WMAS_M4_OK);
        }
        wmas_m4_tick(&app);
        assert(app.mesh.active_map_id == WMAS_CTRL_DEFAULT_MAP_ID);
    }
    m.frame_count = 131u;
    m.now_us = 131u * 500u;
    wmas_m4_tick(&app);
    assert(app.mesh.active_map_id == 7u);
    assert(app.mesh.stat_map0_exits == 1u);

    /* Coordinator answers STATE_REQ with STATE_RESP */
    m.tx_count = 0u;
    wmas_mesh_pack_state_req(req, 9u, 12u, 3u);
    assert(wmas_m4_rx_mesh_frame(&app, 12u, req, sizeof(req)) == WMAS_M4_OK);
    wmas_m4_tick(&app);
    assert(find_tx_type(&m, WMAS_MESH_MSG_STATE_RESP, &rec) == 1);

    /* Exact activation of epoch 4 / Map 2 at frame 200 */
    for (f = 132u; f <= 200u; f++) {
        m.frame_count = f;
        m.now_us = f * 500u;
        if ((f % 10u) == 0u) {
            assert(wmas_m4_rx_mesh_frame(&app, 0u, ka, sizeof(ka)) ==
                   WMAS_M4_OK);
        }
        wmas_m4_tick(&app);
    }
    assert(app.mesh.active_map_id == 2u && app.mesh.epoch == 4u);

    /* Immediate Map 0 fallback on same-epoch map conflict */
    wmas_mesh_pack_hop_announce(ann, 5u, 4u, 4u, 6u, 100u, 300u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ann, sizeof(ann)) == WMAS_M4_OK);
    assert(app.mesh.state == WMAS_MESH_STATE_MAP0_FALLBACK);
    assert(app.mesh.active_map_id == WMAS_CTRL_DEFAULT_MAP_ID);

    /* Re-sync with epoch 15, then verify 4-bit wrap 15->0 OK & 0->7 diverges */
    m.frame_count = 310u;
    wmas_mesh_pack_state_resp(resp, 15u, 7u, 0u, 2u, 200u, 510u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, resp, sizeof(resp)) == WMAS_M4_OK);
    wmas_mesh_pack_hop_announce(ann, 6u, 0u, 1u, 2u, 100u, 510u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ann, sizeof(ann)) == WMAS_M4_OK);
    assert(app.mesh.state == WMAS_MESH_STATE_SYNC && app.mesh.epoch == 0u);
    wmas_mesh_pack_hop_announce(ann, 7u, 7u, 8u, 6u, 100u, 600u);
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ann, sizeof(ann)) == WMAS_M4_OK);
    assert(app.mesh.state == WMAS_MESH_STATE_MAP0_FALLBACK);

    /* CRC bit flip rejected */
    ann[1] ^= 0x04u;
    assert(wmas_m4_rx_mesh_frame(&app, 0u, ann, sizeof(ann)) == WMAS_M4_ERR_CRC);
    assert(m.coex_violation == 0u && m.crc_violation == 0u);
    assert(m.pa_lna_violation == 0u);
}

/* ------------------------------------------------------------------ */
/* Test 7: Full unified wmas_m4_app integration                        */
/* ------------------------------------------------------------------ */
static void test_m4_app_integration(void)
{
    mock_plat_t m;
    wmas_m4_app_t app;
    wmas_ul_cmd_in_t ul_in;
    wmas_ul_mic_state_t ul_out;
    mock_tx_rec_t rec;
    uint32_t f;

    init_booted_app(&app, &m, 1u, 7u);
    app.rf.active_profile = 1u;
    app.rf.active_freq_hz = 658000000ULL;

    /* Schedule coordinated D7 hop to Map 2 at frame 150 */
    assert(wmas_m4_schedule_map_hop(&app, 2u, 2u, 150u) == WMAS_M4_OK);

    /* Service UL PC/TA for mic 3 and forward command over D7 mesh */
    memset(&ul_in, 0, sizeof(ul_in));
    ul_in.rx_power_q8 = (int16_t)(-50 * 256); /* too loud -> step down */
    ul_in.ta_ovr_en = 1u;
    ul_in.ta_ovr_valid = 1u;
    ul_in.ta_err_ovr = 3; /* late -> TA +1 */
    assert(wmas_m4_service_ul_mic(&app, 3u, &ul_in, &ul_out) == WMAS_M4_OK);
    assert(ul_out.tpc_cmd == WMAS_UL_CMD_DOWN && ul_out.ta_samples == 1u);
    assert(app.stat_ul_mesh_forwards == 1u);

    /* Tick through frame 150 (drain UL_TPC_TA + hop announce + activate) */
    for (f = 0u; f <= 156u; f++) {
        m.frame_count = f;
        m.now_us = f * 500u;
        m.sample_idx = 0u;
        wmas_m4_tick(&app);
    }
    assert(find_tx_type(&m, WMAS_MESH_MSG_UL_TPC_TA, &rec) == 1);
    assert(app.mesh.active_map_id == 2u && app.mesh.epoch == 2u);
    assert(app.rf.active_profile == 2u);
    assert(app.rf.stat_r2_hops == 1u);

    /* Trigger Regime 3 emergency hop from app */
    assert(wmas_m4_trigger_emergency_hop(&app, 690000000ULL, 6) == WMAS_M4_OK);
    m.frame_count = 157u;
    m.now_us = 157u * 500u;
    wmas_m4_tick(&app);
    m.frame_count = 164u;
    m.now_us = 157u * 500u + WMAS_AD936X_REGIME3_MUTE_DEF_US;
    wmas_m4_tick(&app);
    assert(app.rf.regime == WMAS_REGIME_1_STEADY_TDD);
    assert(app.rf.active_profile == 6u);
    assert(app.rf.stat_r3_hops == 1u);
    assert(m.coex_violation == 0u && m.crc_violation == 0u);
    assert(m.pa_lna_violation == 0u);
}

int main(void)
{
    test_crc16_and_coex_boundaries();
    test_regime1_turnaround_and_overrun();
    test_regime2_and_regime3_transitions();
    test_ul_pc_and_ta_edges();
    test_d7_preload_coex_and_wraparound();
    test_missed_hb_map0_fallback_and_rendezvous();
    test_m4_app_integration();
    printf("PASS: all 7 M4/M5 C99 firmware test suites succeeded.\n");
    return 0;
}
