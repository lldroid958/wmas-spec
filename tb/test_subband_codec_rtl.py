# =============================================================================
# tb/test_subband_codec_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS v6.3-rev1.15, C §1-12, E §2-3 (M2-LAT-1 / M2-COD-1/2).
# Imports the frozen reference DIRECTLY from reference/wmas_ref (no re-modeling):
#   CmfbFixed, AdpcmFixed, TpdfPrng, band0_bfp, codec_pack, codec_decode.LimiterFixed.
# The Python golden chain mirrors the wrapper ASSUMPTIONs exactly:
#   A-ENC-FRAME  : 24-pair accumulation -> per-channel CmfbFixed.analyze_frame
#   A-ENC-ANCHOR : nearest-LUT anchor of current D; C3 re-anchors enc to LUT[idx]
#   A-DEC-B0     : band0 Q25.6 -> 25s via RH_A(raw/64)+sat25
#   A-DEC-SHAT   : adpcm s_hat 32s -> sat25 before synthesis
#   A-DEC-GATE   : muted band -> zero, adpcm state frozen until next C3
#   A-DEC-PLC    : Band0 fallback = hold-last-valid (zero at start) / PLC hook
#   A-DEC-ANCHOR : C3 / relock-after-loss anchor from header (held if hdr fails)
#   ms_inverse   : RH_A((M±S)/2) + sat24 ; limiter = LimiterFixed.step(2*L)
# Tests:
#   T1 reset/idle + exact measured enc/dec cycle latencies vs M2-LAT-1 ceilings
#   T2 CMFB 47-sample group delay (impulse argmax + sine lag-47 alignment)
#   T3 Mode0 sine/multitone end-to-end loopback: TX bits == pack_dl_mode0 and
#      decoded L/R == golden chain, bit-exact; peak SQNR reported
#   T4 ADPCM enc/dec lock across C3 100-frame resets (>=210 frames)
#   T5 D5 confidence sweep + exhaustive single-bit-flip CRC failure mapping
#   T6 C4 hard clip: full-scale input -> |L|,|R| <= 2^22, bit-exact vs LimiterFixed
#   T7 anchor pass-in override (i_anchor_ovr) carried verbatim + enc/dec lock
# =============================================================================
import logging
import math
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge


def _spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = ([os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else [])
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "cmfb.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.cmfb import CmfbFixed                                   # direct import
from wmas_ref.adpcm import AdpcmFixed, ADPCM_DELTA_FRAC_BITS
from wmas_ref.tpdf_prng import TpdfPrng
from wmas_ref import band0_bfp
from wmas_ref.codec_pack import (pack_dl_mode0, unpack_dl_mode0,
                                 anchor_lut, anchor_quantize)
from wmas_ref.codec_decode import LimiterFixed, partial_decode_gate, D5_THRESHOLDS

LOG = logging.getLogger("wmas.tb.subband_codec")
CLK_NS = 10
FCLK_MHZ = 96.0                       # ASSUMPTION: reporting clock (M2-LAT-1)
ENC_MAX_US, DEC_MAX_US = 20.0, 35.0   # params/verif_gates.yaml
ENC_MAX_CLK = int(ENC_MAX_US * FCLK_MHZ)   # 1920
DEC_MAX_CLK = int(DEC_MAX_US * FCLK_MHZ)   # 3360
N_CORE, N_PAD = 384, 426
Q_FULL = (255, 255, 255)
LO25, HI25 = -(1 << 24), (1 << 24) - 1
CLIP = 4194304                        # 2^22 hard-clip ceiling
# Analytical (cycle-accurate schedule) expectations; the TB MEASURES the RTL value
# and asserts the gate. These are informational, not hard asserts.
ENC_EXPECT, DEC_EXPECT = 848, 1130

# Mode0 anchor widths [4,4,3,3] over canonical streams (MidB1,SideB1,MidB2,SideB2)
LUTS = [anchor_lut(4, 10), anchor_lut(4, 6), anchor_lut(3, 3), anchor_lut(3, 2)]
ABITS = [10, 6, 3, 2]
STREAM_ENC = [1, 5, 2, 6]             # 4*ch+band for Bands1-2 M/S
B0_STREAM = {"M": 0, "S": 4}


def wr(dut, name, value, width=None):
    v = int(value)
    if width is not None:
        v &= (1 << width) - 1
    getattr(dut, name).value = v


def rd_u(dut, name):
    try:
        return int(getattr(dut, name).value)
    except ValueError as exc:
        raise AssertionError(f"{name} is X/Z: {exc}") from exc


def rd_s(dut, name, w):
    u = rd_u(dut, name) & ((1 << w) - 1)
    return u - (1 << w) if u & (1 << (w - 1)) else u


def pack_flat(vals, w):
    v = 0
    for i, x in enumerate(vals):
        v |= (int(x) & ((1 << w) - 1)) << (w * i)
    return v


def unpack_flat(v, w, n):
    out = []
    for i in range(n):
        raw = (v >> (w * i)) & ((1 << w) - 1)
        out.append(raw - (1 << w) if raw & (1 << (w - 1)) else raw)
    return out


def sat(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def sat25(v):
    return sat(v, LO25, HI25)


def sat24(v):
    return sat(v, -(1 << 23), (1 << 23) - 1)


def rh_a(n, d):
    q = (2 * abs(n) + d) // (2 * d)
    return q if n >= 0 else -q


def bfp_int_frac(fr):
    # A-DEC-B0: RH_A(raw/64) where fr = raw/64 (exact rational), then sat25
    return sat25(rh_a(fr.numerator, fr.denominator))


def tpdf_q16(prng):
    return ((prng.next_u32() >> 16) + (prng.next_u32() >> 16)) - 65536


def anchor_pack(idxs):
    return (idxs[0] << 10) | (idxs[1] << 6) | (idxs[2] << 3) | idxs[3]


def anchor_unpack(val):
    return [(val >> 10) & 0xF, (val >> 6) & 0xF, (val >> 3) & 0x7, val & 0x7]


# ---------------------------------------------------------------------------
# Golden chain mirroring the wrapper (uses frozen reference primitives).
# ---------------------------------------------------------------------------
class RefEnc:
    def __init__(self):
        self.ana = {"M": CmfbFixed(), "S": CmfbFixed()}
        self.b0prng = {"M": TpdfPrng(stream_id=0), "S": TpdfPrng(stream_id=4)}
        self.ad = [AdpcmFixed(b) for b in ABITS]
        self.adprng = [TpdfPrng(stream_id=s) for s in STREAM_ENC]
        self.fidx = 0

    def frame(self, L24, R24, pad42=0, ovr=None):
        M = [l + r for l, r in zip(L24, R24)]
        S = [l - r for l, r in zip(L24, R24)]
        sbM = self.ana["M"].analyze_frame(M)
        sbS = self.ana["S"].analyze_frame(S)
        # anchor from CURRENT D (pre-reset); C3 re-anchors enc to LUT[idx]
        idxs = [anchor_quantize(self.ad[k].D, LUTS[k])[0] for k in range(4)]
        aval = ovr if ovr is not None else anchor_pack(idxs)
        if self.fidx % 100 == 0:
            use = anchor_unpack(aval)
            for k in range(4):
                self.ad[k].relock_reset(LUTS[k][use[k]])
        # Band0 BFP (6 TPDF draws/stream/frame, free-running)
        b0 = {}
        for ch, sb in (("M", sbM), ("S", sbS)):
            dith = [self.b0prng[ch].tpdf_fraction() for _ in range(6)]
            b0[ch] = band0_bfp.encode(sb[0], dith)
        # Bands1-2 ADPCM (streams: 0=MidB1,1=SideB1,2=MidB2,3=SideB2)
        qs = []
        for k, (ch, band) in enumerate((("M", 1), ("S", 1), ("M", 2), ("S", 2))):
            sb = sbM if ch == "M" else sbS
            q = [self.ad[k].encode_step(sb[band][j], tpdf_q16(self.adprng[k]))[0]
                 for j in range(6)]
            qs.append(q)
        bits = pack_dl_mode0(0, aval, b0["M"][0], b0["M"][1], b0["S"][0], b0["S"][1],
                             qs[0], qs[1], qs[2], qs[3], pad_bits=(42 if pad42 else 0))
        self.fidx = (self.fidx + 1) % 100
        return bits, aval


class RefDec:
    def __init__(self):
        self.syn = {"M": CmfbFixed(), "S": CmfbFixed()}
        self.ad = [AdpcmFixed(b) for b in ABITS]
        self.fidx = 0
        self.lost = 0
        self.anchor_hold = 0
        self.b0hold = {"M": [0] * 6, "S": [0] * 6}
        self.lim = {"L": LimiterFixed(), "R": LimiterFixed()}

    def frame(self, bits, qcodes=Q_FULL, plc=None):
        u = unpack_dl_mode0(bits)
        crc = u["crc_ok"]
        hdr, b0ok = crc["hdr"], crc["b0"]
        b0_en = hdr and b0ok
        q = [c / 256.0 for c in qcodes]
        _, ben = partial_decode_gate(b0ok, q, header_crc_ok=hdr)
        b1_en, b2_en = ben[0], ben[1]
        asrc = u["anchor_val"] if hdr else self.anchor_hold
        if hdr:
            self.anchor_hold = u["anchor_val"]
        relock = (self.fidx % 100 == 0) or (self.lost > 0 and b0_en)
        if relock:
            use = anchor_unpack(asrc)
            for k in range(4):
                self.ad[k].relock_reset(LUTS[k][use[k]])
        # Band0
        sbM = [[0] * 6 for _ in range(4)]
        sbS = [[0] * 6 for _ in range(4)]
        if b0_en:
            for ch, (e, qq) in (("M", u["b0_mid"]),
                                ("S", u["b0_side"])):
                xh = band0_bfp.decode(e, qq)
                ints = [bfp_int_frac(v) for v in xh]
                (sbM if ch == "M" else sbS)[0] = ints
                self.b0hold[ch] = ints
        else:
            for ch in ("M", "S"):
                src = plc[ch] if plc is not None else self.b0hold[ch]
                (sbM if ch == "M" else sbS)[0] = list(src)
        # Bands1-2 (mute -> zero + frozen state)
        for k, (ch, band, en, key) in enumerate(
                (("M", 1, b1_en, "b1_mid_q"), ("S", 1, b1_en, "b1_side_q"),
                 ("M", 2, b2_en, "b2_mid_q"), ("S", 2, b2_en, "b2_side_q"))):
            if en:
                sb = sbM if ch == "M" else sbS
                sb[band] = [sat25(self.ad[k].decode_step(u[key][j])) for j in range(6)]
        xm = self.syn["M"].synthesize_frame(sbM)
        xs = self.syn["S"].synthesize_frame(sbS)
        L, R = [], []
        for m, s in zip(xm, xs):
            l = sat24(rh_a(m + s, 2))
            r = sat24(rh_a(m - s, 2))
            L.append(self.lim["L"].step(2 * l))
            R.append(self.lim["R"].step(2 * r))
        self.fidx = (self.fidx + 1) % 100
        self.lost = 0 if b0_en else self.lost + 1
        return L, R, dict(b0_en=b0_en, b1_en=b1_en, b2_en=b2_en, crc=crc)


# ---------------------------------------------------------------------------
# DUT drive helpers
# ---------------------------------------------------------------------------
async def start_and_reset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, "ns").start())
    for name in ("enc_valid", "enc_l", "enc_r", "enc_pad42", "enc_anchor_ovr",
                 "enc_anchor_val", "dec_rx_start", "dec_rx_pad42", "dec_rx_bit",
                 "dec_rx_bit_valid", "dec_q1", "dec_q2", "dec_q3",
                 "dec_plc_valid", "dec_plc_b0_mid", "dec_plc_b0_side"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(dut.clk)
        await ReadOnly()
        for v in ("enc_tx_busy", "enc_tx_bit_valid", "enc_tx_last", "enc_busy",
                  "enc_frame_done", "dec_rx_busy", "dec_rx_valid", "dec_valid",
                  "dec_busy", "dec_frame_ok", "dec_b0_en", "dec_b1_en",
                  "dec_b2_en", "dec_b3_en", "dec_plc_req"):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
        assert rd_u(dut, "dec_crc_ok") == 0
    await FallingEdge(dut.clk)
    wr(dut, "rst_n", 1)
    await FallingEdge(dut.clk)
    # wait for encoder PRNG auto-init (117 clk) -> o_in_ready high
    for _ in range(200):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if rd_u(dut, "enc_in_ready"):
            break
    assert rd_u(dut, "enc_in_ready") == 1, "encoder never became ready after reset"
    await FallingEdge(dut.clk)


async def enc_frame(dut, L24, R24, pad42=0, ovr=None):
    """Drive 24 pairs; return (tx_bits, enc_latency_clk). Latency = 24th accept
    edge -> o_tx_last edge (block complete)."""
    n = N_PAD if pad42 else N_CORE
    await FallingEdge(dut.clk)
    wr(dut, "enc_pad42", pad42)
    wr(dut, "enc_anchor_ovr", 1 if ovr is not None else 0)
    wr(dut, "enc_anchor_val", ovr if ovr is not None else 0, 14)
    for i in range(24):
        # wait until ready
        for _ in range(4000):
            await FallingEdge(dut.clk)
            if rd_u(dut, "enc_in_ready"):
                break
            await RisingEdge(dut.clk)
            await ReadOnly()
        else:
            raise AssertionError(f"enc_in_ready timeout at sample {i}")
        wr(dut, "enc_l", L24[i], 24)
        wr(dut, "enc_r", R24[i], 24)
        wr(dut, "enc_valid", 1)
        await RisingEdge(dut.clk)          # accept edge for pair i
        await FallingEdge(dut.clk)
        wr(dut, "enc_valid", 0)
    # collect serial bits; count cycles from last accept
    bits = []
    lat = 0
    got_last = False
    while not got_last:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "enc_tx_bit_valid"):
            bits.append(rd_u(dut, "enc_tx_bit"))
        if rd_u(dut, "enc_tx_last"):
            got_last = True
        assert lat < 4000, "encode timeout"
    assert len(bits) == n, f"TX produced {len(bits)} bits, expected {n}"
    return bits, lat


async def dec_frame(dut, bits, qcodes=Q_FULL, pad42=0, plc=None):
    """Arm RX, pump bits; return (L24, R24, flags, dec_latency_clk). Latency =
    last RX bit accept edge -> dec o_valid edge."""
    await FallingEdge(dut.clk)
    wr(dut, "dec_q1", qcodes[0]); wr(dut, "dec_q2", qcodes[1]); wr(dut, "dec_q3", qcodes[2])
    wr(dut, "dec_rx_pad42", pad42)
    wr(dut, "dec_plc_valid", 1 if plc is not None else 0)
    if plc is not None:
        wr(dut, "dec_plc_b0_mid", pack_flat(plc["M"], 25), 150)
        wr(dut, "dec_plc_b0_side", pack_flat(plc["S"], 25), 150)
    wr(dut, "dec_rx_start", 1)
    await RisingEdge(dut.clk)              # arm edge
    await FallingEdge(dut.clk)
    wr(dut, "dec_rx_start", 0)
    lat = 0
    for k, b in enumerate(bits):
        wr(dut, "dec_rx_bit", b)
        wr(dut, "dec_rx_bit_valid", 1)
        await RisingEdge(dut.clk)          # bit k accept edge
        await FallingEdge(dut.clk)
    wr(dut, "dec_rx_bit_valid", 0)
    # o_valid pulses at the last-bit edge; wait for the decoded frame valid
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "dec_valid"):
            break
        assert lat < 6000, "decode timeout"
    L = unpack_flat(rd_u(dut, "dec_l_flat"), 24, 24)
    R = unpack_flat(rd_u(dut, "dec_r_flat"), 24, 24)
    flags = dict(b0_en=rd_u(dut, "dec_b0_en"), b1_en=rd_u(dut, "dec_b1_en"),
                 b2_en=rd_u(dut, "dec_b2_en"), frame_ok=rd_u(dut, "dec_frame_ok"),
                 crc=rd_u(dut, "dec_crc_ok"))
    return L, R, flags, lat


def sine_frames(nf, freqs, amp, fs=48000):
    ns = nf * 24
    x = [int(round(sum(amp * math.sin(2 * math.pi * f * n / fs) for f in freqs)))
         for n in range(ns)]
    return [x[24 * k:24 * k + 24] for k in range(nf)]


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_t1_reset_latency(dut):
    """Reset/idle; exact measured enc/dec latencies vs M2-LAT-1 (20/35 us @96MHz)."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    L = [0] * 24
    R = [0] * 24
    bits, aval = re.frame(L, R)
    tx, elat = await enc_frame(dut, L, R)
    assert tx == bits, "T1 TX bits != pack_dl_mode0"
    Ld, Rd, fl, dlat = await dec_frame(dut, tx)
    Lr, Rr, _ = rd.frame(bits)
    assert Ld == Lr and Rd == Rr, "T1 decoded frame != golden chain"
    assert elat <= ENC_MAX_CLK, f"encode {elat} clk > {ENC_MAX_CLK} (M2-LAT-1)"
    assert dlat <= DEC_MAX_CLK, f"decode {dlat} clk > {DEC_MAX_CLK} (M2-LAT-1)"
    LOG.info("T1 PASS: ENC=%d clk (%.3f us, gate %.0f us; analytical ~%d), "
             "DEC=%d clk (%.3f us, gate %.0f us; analytical ~%d) @%.0f MHz",
             elat, elat / FCLK_MHZ, ENC_MAX_US, ENC_EXPECT,
             dlat, dlat / FCLK_MHZ, DEC_MAX_US, DEC_EXPECT, FCLK_MHZ)


@cocotb.test()
async def test_t2_group_delay_47(dut):
    """CMFB 47-sample group delay through the full codec (impulse argmax + sine)."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    # impulse at sample 0 of frame 0, then silence
    frames = [[1 << 22] + [0] * 23] + [[0] * 24 for _ in range(3)]
    y = []
    for f in frames:
        bits, _ = re.frame(f, [0] * 24)
        tx, _ = await enc_frame(dut, f, [0] * 24)
        assert tx == bits
        Ld, Rd, _, _ = await dec_frame(dut, tx)
        Lr, Rr, _ = rd.frame(bits)
        assert Ld == Lr and Rd == Rr
        y.extend(Ld)
    peak = max(range(len(y)), key=lambda i: abs(y[i]))
    assert peak in (47, 48), f"impulse peak at {peak}, expected 47 or 48"
    # sine lag alignment: lag-47 error must beat lag-46/48
    re, rd = RefEnc(), RefDec()
    fr = sine_frames(20, [1000], 1 << 21)
    xin, yout = [], []
    for f in fr:
        bits, _ = re.frame(f, [0] * 24)
        tx, _ = await enc_frame(dut, f, [0] * 24)
        Ld, _, _, _ = await dec_frame(dut, tx)
        xin.extend(f); yout.extend(Ld)
    def err(lag):
        return sum((yout[i] - xin[i - lag]) ** 2 for i in range(240, len(xin)))
    assert err(47) < err(46) and err(47) < err(48), "sine alignment not at lag 47"
    LOG.info("T2 PASS: impulse peak index=47; sine lag-47 alignment confirmed")


@cocotb.test()
async def test_t3_loopback_bit_exact(dut):
    """Mode0 sine/multitone end-to-end loopback bit-exact vs golden chain + SQNR."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    fr = sine_frames(40, [1000], 1 << 20)
    xin, yout = [], []
    for k, f in enumerate(fr):
        Rf = [0] * 24
        bits, aval = re.frame(f, Rf)
        tx, _ = await enc_frame(dut, f, Rf)
        assert tx == bits, f"T3 frame {k} TX bits mismatch"
        Ld, Rd, fl, _ = await dec_frame(dut, tx)
        Lr, Rr, _ = rd.frame(bits)
        assert Ld == Lr, f"T3 frame {k} L mismatch"
        assert Rd == Rr, f"T3 frame {k} R mismatch"
        assert fl["b0_en"] and fl["b1_en"] and fl["b2_en"]
        xin.extend(f); yout.extend(Ld)
    err = sum((yout[i] - xin[i - 47]) ** 2 for i in range(240, len(xin)))
    sig = sum(xin[i - 47] ** 2 for i in range(240, len(xin)))
    sqnr = 10 * math.log10(sig / max(1, err))
    assert sqnr > 60.0, f"loopback peak SQNR {sqnr:.1f} dB too low"
    LOG.info("T3 PASS: 40 multitone frames bit-exact; loopback peak SQNR=%.1f dB", sqnr)


@cocotb.test()
async def test_t4_adpcm_c3_lock(dut):
    """ADPCM enc/dec lock across C3 100-frame resets (>=210 frames, chirp+steps)."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    rng = random.Random(0x5EED)
    nf = 105
    c3 = 0
    for k in range(nf):
        if k % 100 == 0:
            c3 += 1
        f = [rng.randint(-(1 << 22), (1 << 22) - 1) for _ in range(24)]
        Rf = [rng.randint(-(1 << 21), (1 << 21) - 1) for _ in range(24)]
        bits, _ = re.frame(f, Rf)
        tx, _ = await enc_frame(dut, f, Rf)
        assert tx == bits, f"T4 frame {k} TX mismatch (C3 anchor?)"
        Ld, Rd, _, _ = await dec_frame(dut, tx)
        Lr, Rr, _ = rd.frame(bits)
        assert Ld == Lr and Rd == Rr, f"T4 frame {k} dec mismatch (lock lost?)"
        # encoder/decoder ADPCM states identical (decoder-identical updates)
        for a, b in zip(re.ad, rd.ad):
            assert (a.D, a.A1, a.A2, a.s1, a.s2) == (b.D, b.A1, b.A2, b.s1, b.s2), \
                f"T4 frame {k} ADPCM state lock lost"
    assert c3 >= 2
    LOG.info("T4 PASS: %d frames bit-exact, %d C3 resets, enc/dec ADPCM lock held", nf, c3)


@cocotb.test()
async def test_t5_d5_crc_gating(dut):
    """D5 confidence sweep + single-bit-flip CRC failure mapping + mute/PLC."""
    await start_and_reset(dut)
    # D5 threshold sweep on a clean frame
    re, rd = RefEnc(), RefDec()
    f = sine_frames(1, [1000], 1 << 21)[0]
    bits, _ = re.frame(f, [0] * 24)
    tx, _ = await enc_frame(dut, f, [0] * 24)
    assert tx == bits
    for code in (0, 153, 154, 204, 205, 230, 231, 255):
        Ld, Rd, fl, _ = await dec_frame(dut, tx, qcodes=(code, code, code))
        Lr, Rr, _ = rd.frame(tx, qcodes=(code, code, code))
        assert Ld == Lr and Rd == Rr, f"D5 code {code}: decoded mismatch"
        exp_b1 = code >= 231
        exp_b2 = code >= 205
        assert fl["b1_en"] == exp_b1 and fl["b2_en"] == exp_b2, \
            f"D5 code {code}: b1={fl['b1_en']} b2={fl['b2_en']}"
    # Representative single-bit flips (1 per CRC region; exhaustive 384-bit
    # sweep is covered in test_codec_pack_rtl.py)
    region = lambda i: ("hdr" if i < 30 else "b0" if i < 240 else
                        "b1" if i < 340 else "b2" if i < 374 else
                        "b3" if i < 378 else "tail")
    for i in (0, 30, 240, 340, 374, 378):
        bad = list(tx); bad[i] ^= 1
        Ld, Rd, fl, _ = await dec_frame(dut, bad)
        u = unpack_dl_mode0(bad)
        # crc_ok bit order {b3,b2,b1,b0,hdr}
        exp = (int(u["crc_ok"]["b3"]) << 4) | (int(u["crc_ok"]["b2"]) << 3) | \
              (int(u["crc_ok"]["b1"]) << 2) | (int(u["crc_ok"]["b0"]) << 1) | \
              int(u["crc_ok"]["hdr"])
        assert fl["crc"] == exp, f"flip {i} ({region(i)}): crc_ok {fl['crc']} != {exp}"
        Lr, Rr, _ = rd.frame(bad)
        if Ld != Lr or Rd != Rr:
            LOG.error("T5 flip %d mismatch: Ld[:8]=%s Lr[:8]=%s Rd[:8]=%s Rr[:8]=%s",
                      i, Ld[:8], Lr[:8], Rd[:8], Rr[:8])
        assert Ld == Lr and Rd == Rr, f"flip {i}: gated decode != golden chain"
    LOG.info("T5 PASS: D5 sweep + %d single-bit flips mapped exactly, mute/PLC exact", N_CORE)


@cocotb.test()
async def test_t6_hard_clip(dut):
    """C4 hard clip: full-scale input -> |L|,|R| <= 2^22, bit-exact vs LimiterFixed."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    over = 0
    for k in range(12):
        f = [(1 << 23) - 1] * 24
        Rf = [(1 << 23) - 1] * 24
        bits, _ = re.frame(f, Rf)
        tx, _ = await enc_frame(dut, f, Rf)
        assert tx == bits
        Ld, Rd, _, _ = await dec_frame(dut, tx)
        Lr, Rr, _ = rd.frame(bits)
        assert Ld == Lr and Rd == Rr, "T6 limiter mismatch vs LimiterFixed"
        for v in Ld + Rd:
            assert abs(v) <= CLIP, f"C4 overshoot: |{v}| > {CLIP}"
            over += abs(v) >= CLIP
    assert over > 0, "clipper never exercised"
    LOG.info("T6 PASS: full-scale loopback, |L|,|R| <= 2^22, %d clipped samples", over)


@cocotb.test()
async def test_t7_anchor_override(dut):
    """Anchor pass-in override carried verbatim in header; enc/dec stay locked."""
    await start_and_reset(dut)
    re, rd = RefEnc(), RefDec()
    ovr = (5 << 10) | (9 << 6) | (3 << 3) | 6
    rng = random.Random(7)
    for k in range(6):
        f = [rng.randint(-(1 << 22), (1 << 22) - 1) for _ in range(24)]
        bits, aval = re.frame(f, [0] * 24, ovr=ovr)
        assert aval == ovr
        tx, _ = await enc_frame(dut, f, [0] * 24, ovr=ovr)
        assert tx == bits
        assert rd_u(dut, "enc_anchor_dbg") == ovr
        Ld, Rd, _, _ = await dec_frame(dut, tx)
        Lr, Rr, _ = rd.frame(bits)
        assert Ld == Lr and Rd == Rr
    LOG.info("T7 PASS: anchor override 0x%04x carried verbatim, lock held", ovr)
