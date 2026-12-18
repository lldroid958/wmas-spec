"""Two-plane control reference model (spec D §1-10).

DL Control Subcarrier 80-bit payload pack/unpack with CRC-16-CCITT-FALSE,
the RK-1/RK-2 autonomous remap state machine (EMA + swap/dwell/return/cooldown),
and standby-slot selection enforcing >= 16 MHz separation from the primary slot.

Normative text: D §1-10, closed by ECO v6.3-rev1.10.
All constants mirror params/ctrl_plane.yaml plus shared PHY/bit-budget params;
tests assert the mirror.  The CRC-16 reuses ``crc_bits`` from
``wmas_ref.codec_decode`` (MSB-first, refin=false), so no second CRC engine exists.
"""
from __future__ import annotations

from typing import Dict, List, Sequence

from wmas_ref.codec_decode import crc_bits

# ---- DL Control SC payload field widths (D §2, params/ctrl_plane.yaml) ----
CTRL_EPOCH_BITS = 4
CTRL_NEXT_EPOCH_BITS = 4
CTRL_ACTIVATION_DELTA_BITS = 12
CTRL_MAP_ID_BITS = 4
CTRL_CRC_BITS = 16
CTRL_RESERVED_BITS = 34
CTRL_PAYLOAD_BITS = 80
CTRL_HEADER_BITS = 24
CTRL_CRC_COVER_BITS = 58
TAIL_BITS = 6                      # shared with params/bit_budget.yaml

# ---- CRC-16-CCITT-FALSE (D §2) ----
CTRL_CRC_POLY = 0x1021
CTRL_CRC_INIT = 0xFFFF
CTRL_CRC_XOROUT = 0x0000
CTRL_CRC_REFIN = False
CTRL_CRC_REFOUT = False
CTRL_CRC_CHECK = 0x29B1

# ---- Autonomous remap (D §3, RK-1/RK-2) ----
REMAP_EMA_LAMBDA = 0.98
REMAP_SWAP_OFFSET_DB = -3.0
REMAP_RETURN_OFFSET_DB = 1.0
REMAP_DWELL_FRAMES = 100
REMAP_DWELL_MS = 50
REMAP_COOLDOWN_FRAMES = 100
REMAP_COOLDOWN_MS = 50
REMAP_STANDBY_MIN_SEP_MHZ = 16.0

# ---- Interference map / split-brain / mesh (D §4-6) ----
IFMAP_BINS = 8
IFMAP_BIN_WIDTH_MHZ = 1.0
CTRL_DEFAULT_MAP_ID = 0
D7_MESH_PRELOAD_LEAD_FRAMES = 100

# ---- Shared PHY constants used by the framing derivation ----
CONTROL_SC = 10
N_SYM_DL_DATA = 8
BITS_PER_SYM_QPSK = 2
FRAMES_PER_S = 2000
FRAME_COUNTER_BITS = 24


def _int_to_bits(value: int, width: int) -> List[int]:
    if not 0 <= value < (1 << width):
        raise ValueError(f"value {value} does not fit in {width} bits")
    return [(value >> (width - 1 - i)) & 1 for i in range(width)]


def _bits_to_int(bits: Sequence[int]) -> int:
    v = 0
    for b in bits:
        v = (v << 1) | (int(b) & 1)
    return v


def _covered_bits(epoch: int, next_epoch: int, activation_delta: int,
                  map_id: int, reserved: int) -> List[int]:
    """The 58-bit pre-CRC payload: 24-bit header then 34 reserved bits (D §2)."""
    return (
        _int_to_bits(epoch, CTRL_EPOCH_BITS)
        + _int_to_bits(next_epoch, CTRL_NEXT_EPOCH_BITS)
        + _int_to_bits(activation_delta, CTRL_ACTIVATION_DELTA_BITS)
        + _int_to_bits(map_id, CTRL_MAP_ID_BITS)
        + _int_to_bits(reserved, CTRL_RESERVED_BITS)
    )


def dl_control_crc(epoch: int, next_epoch: int, activation_delta: int,
                   map_id: int, reserved: int = 0) -> int:
    """CRC-16-CCITT-FALSE over the 58-bit pre-CRC payload (D §2)."""
    return crc_bits(_covered_bits(epoch, next_epoch, activation_delta, map_id, reserved),
                    CTRL_CRC_BITS, CTRL_CRC_POLY, CTRL_CRC_INIT, CTRL_CRC_XOROUT)


def pack_dl_control(epoch: int, next_epoch: int, activation_delta: int,
                    map_id: int, reserved: int = 0) -> List[int]:
    """Pack the 80-bit DL Control SC payload, MSB-first (D §2).

    Field order: epoch, next_epoch, activation_delta, map_id, CRC-16, reserved,
    tail.  Reserved and the K=7 convolutional tail are transmitted as zeros.
    """
    crc = dl_control_crc(epoch, next_epoch, activation_delta, map_id, reserved)
    bits = (
        _int_to_bits(epoch, CTRL_EPOCH_BITS)
        + _int_to_bits(next_epoch, CTRL_NEXT_EPOCH_BITS)
        + _int_to_bits(activation_delta, CTRL_ACTIVATION_DELTA_BITS)
        + _int_to_bits(map_id, CTRL_MAP_ID_BITS)
        + _int_to_bits(crc, CTRL_CRC_BITS)
        + _int_to_bits(reserved, CTRL_RESERVED_BITS)
        + [0] * TAIL_BITS
    )
    assert len(bits) == CTRL_PAYLOAD_BITS
    return bits


def unpack_dl_control(bits: Sequence[int]) -> Dict[str, int]:
    """Unpack an 80-bit payload and recompute the CRC (D §2).

    Returns the fields plus ``crc_ok``.  A CRC failure is reported, not raised;
    the receiver discards the payload and holds the last valid map/epoch.
    The tail is excluded from CRC coverage, so tail-bit errors do not clear crc_ok.
    """
    if len(bits) != CTRL_PAYLOAD_BITS:
        raise ValueError(f"payload must be {CTRL_PAYLOAD_BITS} bits, got {len(bits)}")
    if any(int(b) not in (0, 1) for b in bits):
        raise ValueError("payload bits must be 0/1")
    b = [int(x) & 1 for x in bits]
    epoch = _bits_to_int(b[0:CTRL_EPOCH_BITS])
    next_epoch = _bits_to_int(b[CTRL_EPOCH_BITS:CTRL_EPOCH_BITS + CTRL_NEXT_EPOCH_BITS])
    act_lo = CTRL_EPOCH_BITS + CTRL_NEXT_EPOCH_BITS
    activation_delta = _bits_to_int(b[act_lo:act_lo + CTRL_ACTIVATION_DELTA_BITS])
    map_lo = act_lo + CTRL_ACTIVATION_DELTA_BITS
    map_id = _bits_to_int(b[map_lo:map_lo + CTRL_MAP_ID_BITS])
    crc_lo = map_lo + CTRL_MAP_ID_BITS
    crc_rx = _bits_to_int(b[crc_lo:crc_lo + CTRL_CRC_BITS])
    res_lo = crc_lo + CTRL_CRC_BITS
    reserved = _bits_to_int(b[res_lo:res_lo + CTRL_RESERVED_BITS])
    tail = _bits_to_int(b[res_lo + CTRL_RESERVED_BITS:])
    crc_calc = dl_control_crc(epoch, next_epoch, activation_delta, map_id, reserved)
    return {
        "epoch": epoch,
        "next_epoch": next_epoch,
        "activation_delta": activation_delta,
        "map_id": map_id,
        "crc": crc_rx,
        "reserved": reserved,
        "tail": tail,
        "crc_ok": crc_calc == crc_rx,
    }


class RemapStateMachine:
    """RK-2 swap/dwell/return/cooldown over the RK-1 reported DL SNR aggregate.

    ``snr_primary_db`` is the latched primary-slot reference SNR.  Each
    ``update(snr_inst_db)`` advances the EMA
    ``snr_ema = lambda*snr_ema + (1-lambda)*snr_inst`` and the state machine:

    * PRIMARY -> STANDBY when ``snr_ema < T_swap`` and cooldown has expired.
    * STANDBY -> PRIMARY when at least ``T_dwell`` frames have elapsed on
      standby and ``snr_ema >= T_return``.
    * After a return, swaps are inhibited for ``T_cooldown`` frames.

    ``T_swap = snr_primary + swap_offset`` and
    ``T_return = snr_primary + return_offset`` (D §3.3).
    """

    def __init__(
        self,
        snr_primary_db: float,
        lam: float = REMAP_EMA_LAMBDA,
        swap_offset_db: float = REMAP_SWAP_OFFSET_DB,
        return_offset_db: float = REMAP_RETURN_OFFSET_DB,
        dwell_frames: int = REMAP_DWELL_FRAMES,
        cooldown_frames: int = REMAP_COOLDOWN_FRAMES,
    ) -> None:
        self.snr_primary_db = float(snr_primary_db)
        self.lam = float(lam)
        self.swap_offset_db = float(swap_offset_db)
        self.return_offset_db = float(return_offset_db)
        self.dwell_frames = int(dwell_frames)
        self.cooldown_frames = int(cooldown_frames)
        self.snr_ema = self.snr_primary_db
        self.state = "primary"
        self.standby_frames = 0
        self.cooldown_remaining = 0
        self.swaps = 0
        self.returns = 0

    @property
    def t_swap_db(self) -> float:
        return self.snr_primary_db + self.swap_offset_db

    @property
    def t_return_db(self) -> float:
        return self.snr_primary_db + self.return_offset_db

    def update(self, snr_inst_db: float) -> str:
        self.snr_ema = self.lam * self.snr_ema + (1.0 - self.lam) * float(snr_inst_db)
        if self.state == "primary":
            if self.cooldown_remaining > 0:
                self.cooldown_remaining -= 1
            elif self.snr_ema < self.t_swap_db:
                self.state = "standby"
                self.standby_frames = 0
                self.swaps += 1
        else:
            self.standby_frames += 1
            if self.standby_frames >= self.dwell_frames and self.snr_ema >= self.t_return_db:
                self.state = "primary"
                self.cooldown_remaining = self.cooldown_frames
                self.returns += 1
        return self.state


def select_standby_slot(
    primary_mhz: float,
    candidates_mhz: Sequence[float],
    min_sep_mhz: float = REMAP_STANDBY_MIN_SEP_MHZ,
) -> float:
    """Return the first candidate at least ``min_sep_mhz`` from the primary (D §5).

    Candidates are assumed pre-ranked by the coordinator (e.g. by measured SNR);
    the first that satisfies the >= 16 MHz separation is selected deterministically.
    Raises ValueError if no candidate satisfies the separation.
    """
    for c in candidates_mhz:
        if abs(float(c) - float(primary_mhz)) >= min_sep_mhz:
            return float(c)
    raise ValueError(
        f"no standby candidate satisfies the >= {min_sep_mhz} MHz separation from {primary_mhz} MHz"
    )


# ---- M2 Fixed-Point Remap EMA (ECO v6.3-rev1.14) ---------------------------

import math

REMAP_EMA_NUM = 49
REMAP_EMA_DEN = 50
REMAP_SNR_FRAC_BITS = 16
REMAP_SNR_IN_FRAC_BITS = 8


def _rh_a_div_ctrl(n: int, d: int) -> int:
    q = (2 * abs(n) + d) // (2 * d)
    return q if n >= 0 else -q


def remap_quant_snr_q8(db: float) -> int:
    scale = 1 << REMAP_SNR_IN_FRAC_BITS
    return int(math.floor(db * scale + 0.5)) if db >= 0.0 else -int(math.floor(-db * scale + 0.5))


class RemapFixed:
    """Bit-exact M2 integer-scaled EMA RemapStateMachine (Q8.16, 49/50 exact)."""

    def __init__(
        self,
        primary_snr_db: float,
        dwell_frames: int = REMAP_DWELL_FRAMES,
        cooldown_frames: int = REMAP_COOLDOWN_FRAMES,
    ) -> None:
        shift = REMAP_SNR_FRAC_BITS - REMAP_SNR_IN_FRAC_BITS
        self.ema_q16 = remap_quant_snr_q8(primary_snr_db) << shift
        self.t_swap_q16 = self.ema_q16 - 3 * (1 << REMAP_SNR_FRAC_BITS)
        self.t_ret_q16 = self.ema_q16 + (1 << REMAP_SNR_FRAC_BITS)
        self.dwell_frames = int(dwell_frames)
        self.cooldown_frames = int(cooldown_frames)
        self.state = "primary"
        self.standby_frames = 0
        self.cooldown_remaining = 0
        self.swaps = 0
        self.returns = 0

    def update(self, snr_inst_db: float) -> str:
        shift = REMAP_SNR_FRAC_BITS - REMAP_SNR_IN_FRAC_BITS
        x_q16 = remap_quant_snr_q8(snr_inst_db) << shift
        self.ema_q16 = _rh_a_div_ctrl(REMAP_EMA_NUM * self.ema_q16 + x_q16, REMAP_EMA_DEN)
        if self.state == "primary":
            if self.cooldown_remaining > 0:
                self.cooldown_remaining -= 1
            elif self.ema_q16 < self.t_swap_q16:
                self.state = "standby"
                self.standby_frames = 0
                self.swaps += 1
        else:
            self.standby_frames += 1
            if self.standby_frames >= self.dwell_frames and self.ema_q16 >= self.t_ret_q16:
                self.state = "primary"
                self.cooldown_remaining = self.cooldown_frames
                self.returns += 1
        return self.state
