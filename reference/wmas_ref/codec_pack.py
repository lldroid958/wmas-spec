"""Intra-codeword bit-packing, log-Delta anchor LUTs, and per-band CRC framing (ECO v6.3-rev1.15)."""

from __future__ import annotations

from typing import Sequence

from .codec_decode import (
    BAND0_CRC_INIT,
    BAND0_CRC_POLY,
    BAND0_CRC_XOROUT,
    BAND4_CRC_INIT,
    BAND4_CRC_POLY,
    BAND4_CRC_XOROUT,
    HDR_CRC_INIT,
    HDR_CRC_POLY,
    HDR_CRC_XOROUT,
    UL_CRC_INIT,
    UL_CRC_POLY,
    UL_CRC_XOROUT,
    crc_bits,
)


def u_bits(val: int, width: int) -> list[int]:
    """Serialize unsigned integer ``val`` in ``width`` bits, MSB-first."""
    if val < 0 or val >= (1 << width):
        raise ValueError(f"unsigned value {val} out of {width}-bit range")
    return [(val >> (width - 1 - i)) & 1 for i in range(width)]


def bits_to_u(bits: Sequence[int]) -> int:
    out = 0
    for b in bits:
        out = (out << 1) | (int(b) & 1)
    return out


def s_bits(val: int, width: int) -> list[int]:
    """Serialize signed integer ``val`` in ``width``-bit two's complement, MSB-first."""
    lo, hi = -(1 << (width - 1)), (1 << (width - 1)) - 1
    if val < lo or val > hi:
        raise ValueError(f"signed value {val} out of {width}-bit range")
    return u_bits(val & ((1 << width) - 1), width)


def bits_to_s(bits: Sequence[int]) -> int:
    w = len(bits)
    v = bits_to_u(bits)
    return v - (1 << w) if (v & (1 << (w - 1))) else v


def bfp_codeword(e_b: int, q_samples: Sequence[int], sample_bits: int = 16) -> list[int]:
    """Pack Band 0 codeword: 4-bit exponent first, then 6 signed samples."""
    if len(q_samples) != 6:
        raise ValueError("expected 6 Band 0 samples")
    bits = u_bits(e_b, 4)
    for q in q_samples:
        bits.extend(s_bits(int(q), sample_bits))
    return bits


def unpack_bfp_codeword(bits: Sequence[int], sample_bits: int = 16) -> tuple[int, list[int]]:
    e_b = bits_to_u(bits[:4])
    samples = [bits_to_s(bits[4 + i * sample_bits : 4 + (i + 1) * sample_bits]) for i in range(6)]
    return e_b, samples


def adpcm_codeword(q_samples: Sequence[int], bits_per_sample: int) -> list[int]:
    """Pack 6 ADPCM samples; B=1 uses 1->+1, 0->-1 mid-rise mapping."""
    if bits_per_sample == 0:
        return []
    if len(q_samples) != 6:
        raise ValueError("expected 6 ADPCM samples")
    out: list[int] = []
    if bits_per_sample == 1:
        for q in q_samples:
            if q not in (-1, 1):
                raise ValueError(f"B=1 sample must be +/-1, got {q}")
            out.append(1 if q == 1 else 0)
    else:
        for q in q_samples:
            out.extend(s_bits(int(q), bits_per_sample))
    return out


def unpack_adpcm_codeword(bits: Sequence[int], bits_per_sample: int) -> list[int]:
    if bits_per_sample == 0:
        return [0] * 6
    if bits_per_sample == 1:
        return [1 if int(b) == 1 else -1 for b in bits[:6]]
    return [
        bits_to_s(bits[i * bits_per_sample : (i + 1) * bits_per_sample])
        for i in range(6)
    ]


def anchor_widths(stream_bits: Sequence[int], total_anchor_bits: int = 14) -> list[int]:
    """Allocate anchor bit widths across active streams (canonical order)."""
    n = sum(1 for b in stream_bits if b > 0)
    if n == 0:
        return []
    base, rem = divmod(total_anchor_bits, n)
    return [base + (1 if i < rem else 0) for i in range(n)]


def anchor_lut(width: int, stream_bits: int, delta_frac_bits: int = 10) -> list[int]:
    """Log2-uniform LUT mapping anchor index A in [0, 2^width - 1] to Q25.10 Delta."""
    d_min = 1 << delta_frac_bits
    d_max = (1 << (24 - stream_bits + 1)) << delta_frac_bits
    n_entries = 1 << width
    if n_entries == 1:
        return [d_min]
    out: list[int] = []
    for a in range(n_entries):
        val = int(round(d_min * ((d_max / d_min) ** (a / (n_entries - 1)))))
        out.append(max(d_min, min(d_max, val)))
    out[0] = d_min
    out[-1] = d_max
    return out


def anchor_quantize(delta_q10: int, lut: Sequence[int]) -> tuple[int, int]:
    """Return (best_idx, lut[best_idx]) nearest in log2 space."""
    best_i = min(range(len(lut)), key=lambda i: abs(lut[i] - delta_q10))
    return best_i, lut[best_i]


def pack_dl_mode0(
    mode_id: int,
    anchor_val: int,
    b0_mid_e: int,
    b0_mid_q: Sequence[int],
    b0_side_e: int,
    b0_side_q: Sequence[int],
    b1_mid_q: Sequence[int],
    b1_side_q: Sequence[int],
    b2_mid_q: Sequence[int],
    b2_side_q: Sequence[int],
    pad_bits: int = 0,
) -> list[int]:
    """Pack Mode 0 384-bit DL block (+ optional SR-2 zero pad)."""
    hdr_payload = u_bits(mode_id, 4) + u_bits(anchor_val, 14)
    hdr_crc = u_bits(crc_bits(hdr_payload, 12, HDR_CRC_POLY, HDR_CRC_INIT, HDR_CRC_XOROUT), 12)
    b0_payload = bfp_codeword(b0_mid_e, b0_mid_q, 16) + bfp_codeword(b0_side_e, b0_side_q, 16)
    b0_crc = u_bits(crc_bits(b0_payload, 10, BAND0_CRC_POLY, BAND0_CRC_INIT, BAND0_CRC_XOROUT), 10)
    b1_payload = adpcm_codeword(b1_mid_q, 10) + adpcm_codeword(b1_side_q, 6)
    b1_crc = u_bits(crc_bits(b1_payload, 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT), 4)
    b2_payload = adpcm_codeword(b2_mid_q, 3) + adpcm_codeword(b2_side_q, 2)
    b2_crc = u_bits(crc_bits(b2_payload, 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT), 4)
    b3_crc = u_bits(crc_bits([], 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT), 4)
    tail = [0] * 6
    block = hdr_payload + hdr_crc + b0_payload + b0_crc + b1_payload + b1_crc + b2_payload + b2_crc + b3_crc + tail
    if pad_bits > 0:
        block.extend([0] * pad_bits)
    return block


def unpack_dl_mode0(bits: Sequence[int]) -> dict[str, object]:
    """Unpack Mode 0 384-bit DL block and verify all 5 CRCs."""
    hdr_payload = bits[0:18]
    hdr_crc_rx = bits_to_u(bits[18:30])
    hdr_ok = crc_bits(hdr_payload, 12, HDR_CRC_POLY, HDR_CRC_INIT, HDR_CRC_XOROUT) == hdr_crc_rx
    b0_payload = bits[30:230]
    b0_crc_rx = bits_to_u(bits[230:240])
    b0_ok = crc_bits(b0_payload, 10, BAND0_CRC_POLY, BAND0_CRC_INIT, BAND0_CRC_XOROUT) == b0_crc_rx
    b1_payload = bits[240:336]
    b1_crc_rx = bits_to_u(bits[336:340])
    b1_ok = crc_bits(b1_payload, 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT) == b1_crc_rx
    b2_payload = bits[340:370]
    b2_crc_rx = bits_to_u(bits[370:374])
    b2_ok = crc_bits(b2_payload, 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT) == b2_crc_rx
    b3_crc_rx = bits_to_u(bits[374:378])
    b3_ok = crc_bits([], 4, BAND4_CRC_POLY, BAND4_CRC_INIT, BAND4_CRC_XOROUT) == b3_crc_rx
    b0_mid_e, b0_mid_q = unpack_bfp_codeword(b0_payload[0:100], 16)
    b0_side_e, b0_side_q = unpack_bfp_codeword(b0_payload[100:200], 16)
    return {
        "mode_id": bits_to_u(hdr_payload[0:4]),
        "anchor_val": bits_to_u(hdr_payload[4:18]),
        "crc_ok": {"hdr": hdr_ok, "b0": b0_ok, "b1": b1_ok, "b2": b2_ok, "b3": b3_ok},
        "b0_mid": (b0_mid_e, b0_mid_q),
        "b0_side": (b0_side_e, b0_side_q),
        "b1_mid_q": unpack_adpcm_codeword(b1_payload[0:60], 10),
        "b1_side_q": unpack_adpcm_codeword(b1_payload[60:96], 6),
        "b2_mid_q": unpack_adpcm_codeword(b2_payload[0:18], 3),
        "b2_side_q": unpack_adpcm_codeword(b2_payload[18:30], 2),
    }


def pack_ul(
    exp_anchor_12: int,
    b0_q14: Sequence[int],
    b1_q7: Sequence[int],
    b2_q3: Sequence[int],
    pad_bits: int = 0,
) -> list[int]:
    """Pack 174-bit UL block (12 exp/anchor + 144 audio + 12 CRC + 6 tail + optional pad)."""
    if len(b0_q14) != 6:
        raise ValueError("expected 6 UL Band 0 samples")
    audio: list[int] = []
    for q in b0_q14:
        audio.extend(s_bits(int(q), 14))
    audio.extend(adpcm_codeword(b1_q7, 7))
    audio.extend(adpcm_codeword(b2_q3, 3))
    covered = u_bits(exp_anchor_12, 12) + audio  # 156 bits
    crc = u_bits(crc_bits(covered, 12, UL_CRC_POLY, UL_CRC_INIT, UL_CRC_XOROUT), 12)
    block = covered + crc + [0] * 6
    if pad_bits > 0:
        block.extend([0] * pad_bits)
    return block
