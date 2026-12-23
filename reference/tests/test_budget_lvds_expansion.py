#!/usr/bin/env python3
"""Unit tests for tools/budget_lvds_expansion.py (Area 6 / Qwen Task 15).

Run from repo root:
  python -m unittest reference/tests/test_budget_lvds_expansion.py -v
or:
  python -m unittest discover -s reference/tests -p "test_budget_lvds_expansion.py" -v

Most tests are self-contained; TestParams/TestCLI read the real params/*.yaml
and assert fallback_count == 0 (zero silent YAML fallbacks).
"""
import contextlib
import csv
import io
import json
import math
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import budget_lvds_expansion as ble  # noqa: E402

PAR, PAR_WARN, PAR_FB = ble.load_required_params(ROOT / "params")
CRC = ble.crc_config_from_params(PAR)
PHASE_BITS = int(PAR["tdd_phase_bits"]["value"])
FC_BITS = int(PAR["frame_counter_bits"]["value"])


def mkframe(fs=96000, ep=ble.ENDPOINT_IEM_RX, lanes=2, slots=(0x7FFFFF, 0x800000),
            phase=9, fc=0x123456, cap=0xA5A5, telem=bytes(range(8))):
    return ble.LexFrame(ble.LEX_PROTOCOL_VERSION, ep, fs, lanes, cap, phase, fc,
                        list(slots), telem)


def flip_bits(data: bytes, positions) -> bytes:
    b = bytearray(data)
    for pos in positions:
        b[pos // 8] ^= 1 << (7 - (pos % 8))
    return bytes(b)


class TestParams(unittest.TestCase):
    def test_fallback_count_zero(self):
        self.assertEqual(PAR_FB, 0, msg=f"warnings: {PAR_WARN}")
        for k, v in PAR.items():
            self.assertNotIn("FALLBACK", v["source"], msg=k)

    def test_repo_values(self):
        expect = {
            "f_s": 9_600_000.0, "superframe_us": 500.0, "frames_per_s": 2000.0,
            "audio_fs_hz": 48_000.0, "clock_ref_hz": 40_000_000.0,
            "limit_ms": 3.00, "total_iem_fast": 2.16, "total_mic_fast": 2.01,
            "tdd_phase_bits": 4, "frame_counter_bits": 24,
            "ctrl_crc_poly": 0x1021, "ctrl_crc_init": 0xFFFF, "ctrl_crc_xorout": 0x0000,
            "ctrl_crc_check": 0x29B1, "ctrl_crc_bits": 16,
            "uhf_low_mhz": 614.0, "uhf_high_mhz": 698.0, "imda_27a_low_mhz": 470.0,
        }
        for k, v in expect.items():
            self.assertEqual(PAR[k]["value"], v, msg=k)
        self.assertIs(PAR["ctrl_crc_refin"]["value"], False)
        self.assertIs(PAR["ctrl_crc_refout"]["value"], False)

    def test_missing_dir_is_loud(self):
        par, warns, fb = ble.load_required_params(ROOT / "no_such_params_dir")
        self.assertEqual(fb, len(ble.REQUIRED_PARAMS))
        self.assertTrue(warns)
        for v in par.values():
            self.assertIn("FALLBACK", v["source"])

    def test_repo_crosschecks(self):
        pv = {k: v["value"] for k, v in PAR.items()}
        self.assertEqual(pv["f_s"], 200.0 * pv["audio_fs_hz"])           # PHY-07
        self.assertAlmostEqual(pv["clock_ref_hz"], pv["audio_fs_hz"] * 2500.0 / 3.0, delta=1e-6)
        self.assertAlmostEqual(pv["superframe_us"] * pv["frames_per_s"], 1e6, delta=1e-6)
        self.assertEqual(ble.crc16(b"123456789", CRC), int(pv["ctrl_crc_check"]))

    def test_yaml_subset_parser(self):
        yml = (
            '# comment\n'
            'a: {value: 0x1021, unit: poly, spec: "D §2 (x^16+x^12+x^5+1)"}\n'
            'b: {value: false, unit: bool, spec: "A §5, B §2"}   # trailing comment\n'
            'c: {value: [7, 13], unit: index, spec: "B §4.1"}\n'
            'd: {value: 1.0e-7, unit: prob, spec: "A §3.1"}\n'
            'e: {value: 9_600_000, unit: Hz, spec: "B §2"}\n'
            'f: {value: "2500/3", unit: ratio, spec: "A §6.1"}\n'
        )
        t = ble.parse_simple_yaml(yml)
        self.assertEqual(t["a"]["value"], 0x1021)
        self.assertIs(t["b"]["value"], False)
        self.assertEqual(t["b"]["spec"], "A §5, B §2")     # comma inside quotes survives
        self.assertEqual(t["c"]["value"], [7, 13])
        self.assertAlmostEqual(t["d"]["value"], 1e-7)
        self.assertEqual(t["e"]["value"], 9600000)
        self.assertEqual(t["f"]["value"], "2500/3")


class TestCRC(unittest.TestCase):
    def test_check_value_known_answer(self):
        # CRC-16-CCITT-FALSE check value, self-contained known answer.
        self.assertEqual(ble.crc16(b"123456789", ble.CrcConfig()), 0x29B1)
        self.assertEqual(ble.crc16(b"123456789", CRC), 0x29B1)

    def test_empty_is_init(self):
        self.assertEqual(ble.crc16(b"", CRC), 0xFFFF)

    def test_single_bit_corruption_all_positions(self):
        wire = ble.pack_frame(mkframe(), CRC, PHASE_BITS, FC_BITS)
        nbits = len(wire) * 8
        for pos in range(nbits):
            bad = flip_bits(wire, [pos])
            with self.assertRaises(ble.FrameError, msg=f"bit {pos} not detected"):
                ble.unpack_frame(bad, CRC, PHASE_BITS, FC_BITS)

    def test_burst16_corruption_all_offsets(self):
        # CRC-16 detects every burst of length <= 16 in the covered region;
        # bursts touching the preamble/length fields are caught earlier.
        wire = ble.pack_frame(mkframe(), CRC, PHASE_BITS, FC_BITS)
        nbits = len(wire) * 8
        for start in range(nbits - 15):
            bad = flip_bits(wire, range(start, start + 16))
            with self.assertRaises(ble.FrameError, msg=f"burst @{start} not detected"):
                ble.unpack_frame(bad, CRC, PHASE_BITS, FC_BITS)

    def test_audio_bit_flip_reason_is_crc(self):
        wire = ble.pack_frame(mkframe(), CRC, PHASE_BITS, FC_BITS)
        audio_bit = (2 + 9) * 8 + 5          # inside first 24-bit audio slot
        bad = flip_bits(wire, [audio_bit])
        with self.assertRaises(ble.FrameError) as cm:
            ble.unpack_frame(bad, CRC, PHASE_BITS, FC_BITS)
        self.assertEqual(cm.exception.reason, "crc")


class TestSerializer(unittest.TestCase):
    def test_roundtrip_48k_and_96k(self):
        for fs in (48000, 96000):
            for ep in (ble.ENDPOINT_BASE, ble.ENDPOINT_IEM_RX, ble.ENDPOINT_MIC_TX):
                for lanes in (1, 2, 4):
                    for slots in ([0x000000, 0xFFFFFF], [0x800000, 0x7FFFFF], [0x123456]):
                        for telem in (b"", bytes(range(16)), bytes(range(255))):
                            f = mkframe(fs=fs, ep=ep, lanes=lanes, slots=slots, telem=telem)
                            wire = ble.pack_frame(f, CRC, PHASE_BITS, FC_BITS)
                            back = ble.unpack_frame(wire, CRC, PHASE_BITS, FC_BITS)
                            self.assertEqual(back, f)
                            self.assertEqual(ble.pack_frame(back, CRC, PHASE_BITS, FC_BITS), wire)

    def test_tdd_phase_all_16_codes_and_fc_edges(self):
        for phase in range(1 << PHASE_BITS):           # B §15 codes 0..15
            for fc in (0, 1, (1 << FC_BITS) - 1):
                for cap in (0x0000, 0xFFFF, 0xA5A5):
                    f = mkframe(phase=phase, fc=fc, cap=cap)
                    back = ble.unpack_frame(ble.pack_frame(f, CRC, PHASE_BITS, FC_BITS),
                                            CRC, PHASE_BITS, FC_BITS)
                    self.assertEqual(back.tdd_phase, phase)
                    self.assertEqual(back.frame_counter, fc)
                    self.assertEqual(back.capability_mask, cap)
                    self.assertEqual(back.protocol_version, ble.LEX_PROTOCOL_VERSION)

    def test_field_width_enforcement(self):
        for bad in (mkframe(phase=1 << PHASE_BITS), mkframe(fc=1 << FC_BITS),
                    mkframe(cap=1 << 16), mkframe(slots=[1 << 24]),
                    mkframe(slots=[]), mkframe(telem=bytes(256))):
            with self.assertRaises(ValueError):
                ble.pack_frame(bad, CRC, PHASE_BITS, FC_BITS)
        f = mkframe()
        f.protocol_version = 16
        with self.assertRaises(ValueError):
            ble.pack_frame(f, CRC, PHASE_BITS, FC_BITS)

    def test_lane_striping_roundtrip(self):
        wire = ble.pack_frame(mkframe(), CRC, PHASE_BITS, FC_BITS)
        for lanes in (1, 2, 4):
            lb = ble.stripe_bits(wire, lanes)
            self.assertEqual(lb.shape[0], lanes)
            self.assertEqual(lb.shape[1], math.ceil(len(wire) * 8 / lanes))
            self.assertEqual(ble.unstripe_bits(lb, len(wire) * 8), wire)
            bits = np.unpackbits(np.frombuffer(wire, dtype=np.uint8))
            for i in (0, 1, 7, 8, 100, len(bits) - 1):
                self.assertEqual(lb[i % lanes, i // lanes], bits[i])

    def test_decode_rejects_bad_frames(self):
        wire = ble.pack_frame(mkframe(), CRC, PHASE_BITS, FC_BITS)
        with self.assertRaises(ble.FrameError):                     # bad preamble
            ble.unpack_frame(b"\x00\x00" + wire[2:], CRC, PHASE_BITS, FC_BITS)
        with self.assertRaises(ble.FrameError):                     # runt
            ble.unpack_frame(wire[:10], CRC, PHASE_BITS, FC_BITS)
        with self.assertRaises(ble.FrameError):                     # truncated body
            ble.unpack_frame(wire[:-3], CRC, PHASE_BITS, FC_BITS)
        bad_ver = bytearray(wire)                                   # version nibble -> 2
        bad_ver[2] = (bad_ver[2] & 0x0F) | (2 << 4)
        with self.assertRaises(ble.FrameError) as cm:
            ble.unpack_frame(bytes(bad_ver), CRC, PHASE_BITS, FC_BITS)
        self.assertEqual(cm.exception.reason, "version")


class TestPinBudget(unittest.TestCase):
    def test_all_targets_pass_and_spares_nonnegative(self):
        for tname, plans in ble.TARGET_PLANS.items():
            for plan in plans:
                pb = ble.evaluate_pin_budget(plan, ble.TARGET_GROUPS[tname], lanes=2)
                self.assertTrue(pb["pass"], msg=f"{tname}/{plan.package}: {pb['overflows']}")
                for b in pb["banks"]:
                    self.assertGreaterEqual(b["spare_se"], 0)
                    self.assertGreaterEqual(b["spare_diff_pairs"], 0)
                self.assertGreaterEqual(pb["spare_lvds25_pairs"], 0)
                self.assertGreaterEqual(pb["spare_se_total"], 0)
                self.assertEqual(pb["expansion_pairs"], 7)          # 2*2+3

    def test_expansion_pair_formula(self):
        for lanes, pairs in ((1, 5), (2, 7), (4, 11)):
            self.assertEqual(ble.expansion_pairs(lanes), pairs)

    def test_lanes4_fits(self):
        for tname, plans in ble.TARGET_PLANS.items():
            pb = ble.evaluate_pin_budget(plans[0], ble.TARGET_GROUPS[tname], lanes=4)
            self.assertTrue(pb["pass"], msg=f"{tname}: {pb['overflows']}")
            self.assertEqual(pb["expansion_pairs"], 11)

    def test_pin_overflow_detected(self):
        plan = ble.TARGET_PLANS["iem_artix35t"][0]                  # FTG256
        small = tuple(replace(b, io_total=10) if b.name == plan.expansion_bank else b
                      for b in plan.banks)
        bad = replace(plan, banks=small)
        pb = ble.evaluate_pin_budget(bad, ble.IEM_GROUPS, lanes=2)
        self.assertFalse(pb["pass"])
        self.assertTrue(pb["overflows"])
        exp = next(b for b in pb["banks"] if b["is_expansion_bank"])
        self.assertLess(exp["spare_se"], 0)

    def test_pair_site_overflow_detected(self):
        plan = ble.TARGET_PLANS["mic_artix35t"][0]
        few = tuple(replace(b, diff_pair_sites=2) if b.name == plan.expansion_bank else b
                    for b in plan.banks)
        pb = ble.evaluate_pin_budget(replace(plan, banks=few), ble.MIC_GROUPS, lanes=2)
        self.assertFalse(pb["pass"])
        self.assertTrue(any("pairs" in o for o in pb["overflows"]))

    def test_vcco_placement_consistency(self):
        for tname, plans in ble.TARGET_PLANS.items():
            for plan in plans:
                bank_by_name = {b.name: b for b in plan.banks}
                for g in ble.TARGET_GROUPS[tname]:
                    self.assertEqual(bank_by_name[plan.placement[g.name]].vcco_v, g.vcco_v,
                                     msg=f"{tname}/{plan.package}/{g.name}")
                self.assertEqual(bank_by_name[plan.expansion_bank].vcco_v, 2.5)


class TestCoex(unittest.TestCase):
    def test_96mbps_flagged_uhf_and_ism(self):
        cx = ble.coex_report(96.0, 614.0, 698.0, 470.0, 40e6)
        self.assertEqual(cx["verdict"], "FAIL")
        self.assertGreaterEqual(cx["hits_uhf_active"], 1)
        self.assertGreaterEqual(cx["hits_ism"], 1)
        freqs = {round(h["freq_mhz"], 3) for h in cx["hits"]}
        self.assertIn(624.0, freqs)      # 48 MHz DDR clk x13 (NRZ fundamental)
        self.assertIn(672.0, freqs)      # 96 MHz bit clk x7
        self.assertIn(2448.0, freqs)     # 48 MHz x51 in 2.4 GHz ISM

    def test_192mbps_flagged(self):
        cx = ble.coex_report(192.0, 614.0, 698.0, 470.0, 40e6)
        self.assertEqual(cx["verdict"], "FAIL")
        self.assertIn(672.0, {round(h["freq_mhz"], 3) for h in cx["hits"]})  # 96 MHz x7

    def test_clean_clock_avoids_active_uhf_and_ism(self):
        # 360 Mbps DDR -> 180 MHz clock: 3x180=540 (below 614), 4x180=720 (above
        # 698); ISM 13x180=2340 / 14x180=2520 -> no active-UHF or ISM tone.
        cx = ble.coex_report(360.0, 614.0, 698.0, 470.0, 40e6)
        self.assertEqual(cx["hits_uhf_active"], 0)
        self.assertEqual(cx["hits_ism"], 0)
        self.assertIn(cx["verdict"], ("PASS", "WARN"))

    def test_fully_clean_clock_passes(self):
        # 840 Mbps DDR -> 420 MHz: no harmonic in 470..698 or 2400..2483.5.
        cx = ble.coex_report(840.0, 614.0, 698.0, 470.0, 40e6)
        self.assertEqual(cx["verdict"], "PASS")
        self.assertEqual(cx["hits"], [])

    def test_ism_edge_inclusive(self):
        hits = ble.harmonic_hits(100e6, {"ism_24g": (2400.0, 2483.5)})
        self.assertTrue(any(h["k"] == 24 and abs(h["freq_mhz"] - 2400.0) < 1e-9 for h in hits))

    def test_40mhz_ref_informational_only(self):
        cx = ble.coex_report(360.0, 614.0, 698.0, 470.0, 40e6)
        ref = {round(h["freq_mhz"], 3) for h in cx["sync_ref_40mhz_hits_informational"]}
        self.assertIn(640.0, ref)        # 40 MHz x16 in active UHF (cf. RK-7)
        self.assertIn(680.0, ref)        # 40 MHz x17
        self.assertNotEqual(cx["verdict"], "FAIL")   # ref not forwarded on port


class TestPower(unittest.TestCase):
    def test_battery_runtime_sanity(self):
        pw = ble.power_report(2, 1200.0)
        self.assertGreater(pw["lvds_incremental_mw"], 0.0)
        self.assertGreater(pw["power_with_lvds_mw"], pw["power_base_mw"])
        self.assertLess(pw["runtime_with_lvds_h"], pw["runtime_base_h"])
        self.assertLess(pw["runtime_delta_h"], 0.0)
        self.assertGreater(pw["cell_current_added_ma"], 0.0)
        self.assertAlmostEqual(pw["cell_energy_wh"], 12.6, delta=1e-9)  # 3.5 Ah x 3.6 V

    def test_mains_base_has_no_cell(self):
        pw = ble.power_report(2, None)
        self.assertGreater(pw["lvds_incremental_mw"], 0.0)
        self.assertIsNone(pw["runtime_base_h"])
        self.assertIsNone(pw["runtime_with_lvds_h"])

    def test_isolator_adds_power(self):
        with_iso = ble.power_report(2, 1200.0, isolator=True)
        without = ble.power_report(2, 1200.0, isolator=False)
        self.assertGreater(with_iso["lvds_incremental_mw"], without["lvds_incremental_mw"])

    def test_more_lanes_more_power(self):
        self.assertGreater(ble.power_report(4, 1000.0)["lvds_incremental_mw"],
                           ble.power_report(1, 1000.0)["lvds_incremental_mw"])


class TestLinkBudget(unittest.TestCase):
    def test_geometry_and_latency_96k(self):
        bits = 27 * 8                                  # stereo + 8 B telemetry frame
        lb = ble.link_budget_report(bits, 96000, 2, 384.0, 9.6e6, 500.0, 2000.0, 2.16, 3.00, 24)
        self.assertEqual(lb["clocks_per_sample"], 100.0)
        self.assertTrue(lb["clocks_per_sample_integer"])
        self.assertEqual(lb["samples_per_superframe"], 48.0)
        self.assertAlmostEqual(lb["aggregate_mbps"], 20.736, delta=1e-9)
        self.assertAlmostEqual(lb["ser_latency_us"], 108.0 / 384.0, delta=1e-12)
        self.assertTrue(lb["fits_sample_period"])
        self.assertEqual(lb["required_lanes"], 1)
        self.assertAlmostEqual(lb["total_fast_plus_bridge_ms"], 2.16 + 0.5625 / 1000.0, delta=1e-12)
        self.assertGreater(lb["margin_vs_limit_ms"], 0.0)
        self.assertTrue(lb["pass"])
        self.assertAlmostEqual(lb["frame_counter_wrap_s"], (1 << 24) / 2000.0, delta=1e-9)

    def test_geometry_48k(self):
        lb = ble.link_budget_report(216, 48000, 1, 96.0, 9.6e6, 500.0, 2000.0, 2.16, 3.00, 24)
        self.assertEqual(lb["clocks_per_sample"], 200.0)   # PHY-07
        self.assertEqual(lb["samples_per_superframe"], 24.0)
        self.assertAlmostEqual(lb["aggregate_mbps"], 10.368, delta=1e-9)

    def test_required_lanes_aggregate_base(self):
        bits = 91 * 8                                  # 26-slot TDM bundle, no telemetry
        lb1 = ble.link_budget_report(bits, 96000, 1, 96.0, 9.6e6, 500.0, 2000.0, 2.16, 3.00, 24)
        self.assertAlmostEqual(lb1["aggregate_mbps"], 69.888, delta=1e-9)
        self.assertEqual(lb1["required_lanes"], 1)
        self.assertTrue(lb1["fits_sample_period"])     # 7.583 us < 10.417 us
        lb4 = ble.link_budget_report(bits, 96000, 4, 32.0, 9.6e6, 500.0, 2000.0, 2.16, 3.00, 24)
        self.assertEqual(lb4["required_lanes"], 4)

    def test_slow_line_fails_isochronous(self):
        lb = ble.link_budget_report(216, 96000, 1, 1.0, 9.6e6, 500.0, 2000.0, 2.16, 3.00, 24)
        self.assertFalse(lb["fits_sample_period"])     # 216 us >> 10.417 us
        self.assertFalse(lb["pass"])


class TestCLI(unittest.TestCase):
    def test_end_to_end_all_targets(self):
        with tempfile.TemporaryDirectory() as td:
            jp, cp = Path(td) / "x.json", Path(td) / "x.csv"
            with contextlib.redirect_stdout(io.StringIO()):
                rc = ble.main(["--target", "all", "--audio-fs", "96000", "--lanes", "2",
                               "--out-json", str(jp), "--out-csv", str(cp)])
            self.assertEqual(rc, 0)
            rep = json.loads(jp.read_text(encoding="utf-8"))
            self.assertEqual(rep["fallback_count"], 0)
            self.assertTrue(all(rep["repo_crosschecks"].values()))
            self.assertEqual(set(rep["targets"]),
                             {"base_zynq7020", "iem_artix35t", "mic_artix35t"})
            for t in rep["targets"].values():
                self.assertTrue(t["serializer_selfcheck"])
                for p in t["packages"].values():
                    self.assertTrue(p["overall_pass"])
            with cp.open(encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            self.assertEqual(len(rows), 6)               # 3 targets x 2 packages
            for r in rows:
                self.assertEqual(r["fallback_count"], "0")
                self.assertEqual(r["overall_pass"], "True")

    def test_single_target_48k(self):
        with tempfile.TemporaryDirectory() as td:
            jp = Path(td) / "y.json"
            with contextlib.redirect_stdout(io.StringIO()):
                rc = ble.main(["--target", "iem_artix35t", "--audio-fs", "48000",
                               "--lanes", "1", "--out-json", str(jp)])
            self.assertEqual(rc, 0)
            rep = json.loads(jp.read_text(encoding="utf-8"))
            self.assertEqual(set(rep["targets"]), {"iem_artix35t"})
            self.assertEqual(rep["targets"]["iem_artix35t"]["link_budget"]["clocks_per_sample"], 200.0)

    def test_fail_on_fallback_is_loud(self):
        with tempfile.TemporaryDirectory() as td:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                rc = ble.main(["--target", "mic_artix35t", "--params-dir",
                               str(Path(td) / "missing"), "--fail-on-fallback"])
            self.assertEqual(rc, 3)


if __name__ == "__main__":
    unittest.main()
