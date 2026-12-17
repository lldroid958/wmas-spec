"""Uplink power control, timing advance, and tdd_phase[3:0] encoding.

Normative text: B §12-15 / v6.3 §12-15, closed by ECO v6.3-rev1.9.
All constants mirror params/phy_ctrl_ta.yaml and coex_windows.yaml; tests assert
the mirror.
"""
from __future__ import annotations

import math

F_S_HZ = 9600000
SUPERFRAME_SAMPLES = 4800
SYM_SAMPLES = 276

# ---- UL closed-loop power control (D4) ----
UL_PC_TARGET_DBM = -55.0
UL_PC_DEADBAND_DB = 1.0
UL_PC_STEP_DB = 1.0
UL_PC_RANGE_DB = 30.0
UL_PC_MIN_ERP_DBM = -19.0
UL_PC_MAX_ERP_DBM = 11.0
UL_PC_SLEW_DB_PER_S = 20.0
UL_PC_MAX_STEPS_PER_CMD = 1
UL_PC_CMD_BITS = 2
UL_PC_UPDATE_INTERVAL_FRAMES = 1

# ---- Timing advance ----
TA_RESOLUTION_SAMPLES = 1
TA_SAMPLE_NS = 1e9 / F_S_HZ
TA_MAX_SAMPLES = 7
TA_MAX_RANGE_M = 109.3
TA_TRACKING_ERROR_SAMPLES = 1
TA_UPDATE_INTERVAL_FRAMES = 1
SPEED_OF_LIGHT_M_PER_S = 299792458.0

# ---- tdd_phase[3:0] encoding ----
TDD_PHASE_BITS = 4
TDD_PHASE_STATES = 16
TDD_PHASE_DL_SYNC = 0
TDD_PHASE_DL_DATA_FIRST = 1
TDD_PHASE_DL_DATA_LAST = 8
TDD_PHASE_GUARD = 9
TDD_PHASE_UL_SYNC = 10
TDD_PHASE_UL_DATA_FIRST = 11
TDD_PHASE_UL_DATA_LAST = 15

# ---- Superframe sample boundaries (coex_windows.yaml) ----
DL_SYNC_START = 0
DL_SYNC_END = 275
DL_DATA_START = 276
DL_DATA_END = 2483
GUARD1_START = 2484
GUARD1_END = 2813
UL_SYNC_START = 2814
UL_SYNC_END = 3089
UL_DATA_START = 3090
UL_DATA_END = 4469
GUARD2_START = 4470
GUARD2_END = 4799

UL_ROTATION_SYMS = 6
FRAME_COUNTER_BITS = 24


def _round_half_away(x: float) -> int:
    if x >= 0:
        return int(math.floor(x + 0.5))
    return int(math.ceil(x - 0.5))


def ul_power_control_step(
    current_erp_dbm: float,
    measured_rx_dbm: float,
    target_dbm: float = UL_PC_TARGET_DBM,
    deadband_db: float = UL_PC_DEADBAND_DB,
    step_db: float = UL_PC_STEP_DB,
    min_erp_dbm: float = UL_PC_MIN_ERP_DBM,
    max_erp_dbm: float = UL_PC_MAX_ERP_DBM,
    max_steps_per_cmd: int = UL_PC_MAX_STEPS_PER_CMD,
) -> float:
    """Return the next mic TX ERP after one closed-loop TPC update."""
    error = target_dbm - measured_rx_dbm
    if error > deadband_db:
        steps = max_steps_per_cmd
    elif error < -deadband_db:
        steps = -max_steps_per_cmd
    else:
        steps = 0
    new_erp = current_erp_dbm + steps * step_db
    return max(min_erp_dbm, min(max_erp_dbm, new_erp))


def timing_advance_samples(
    distance_m: float,
    f_s_hz: int = F_S_HZ,
    max_samples: int = TA_MAX_SAMPLES,
    speed_of_light_m_per_s: float = SPEED_OF_LIGHT_M_PER_S,
) -> int:
    """Round-trip TA in samples, clamped to the M2 hardware range."""
    if distance_m < 0:
        raise ValueError("distance_m must be non-negative")
    samples = _round_half_away(2.0 * distance_m * f_s_hz / speed_of_light_m_per_s)
    return max(0, min(max_samples, samples))


def tdd_phase_code(sample_idx: int) -> int:
    """Map a superframe sample index to the 4-bit tdd_phase hardware code."""
    if not 0 <= sample_idx < SUPERFRAME_SAMPLES:
        raise ValueError(f"sample_idx {sample_idx} out of range")
    if DL_SYNC_START <= sample_idx <= DL_SYNC_END:
        return TDD_PHASE_DL_SYNC
    if DL_DATA_START <= sample_idx <= DL_DATA_END:
        return TDD_PHASE_DL_DATA_FIRST + (sample_idx - DL_DATA_START) // SYM_SAMPLES
    if GUARD1_START <= sample_idx <= GUARD1_END:
        return TDD_PHASE_GUARD
    if UL_SYNC_START <= sample_idx <= UL_SYNC_END:
        return TDD_PHASE_UL_SYNC
    if UL_DATA_START <= sample_idx <= UL_DATA_END:
        return TDD_PHASE_UL_DATA_FIRST + (sample_idx - UL_DATA_START) // SYM_SAMPLES
    if GUARD2_START <= sample_idx <= GUARD2_END:
        return TDD_PHASE_GUARD
    raise ValueError(f"sample_idx {sample_idx} not covered by any symbol window")
