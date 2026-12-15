import os, sys, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from wmas_ref import phy_alloc as pa

sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from tools.params import load_params


class PhyAllocM1(unittest.TestCase):
    def test_constants_match_params(self):
        p = load_params()
        pilots, ctrl, clusters = pa.dl_partition()
        self.assertEqual(len(pa.dl_active_bins()), p["active_sc_dl"]["value"])
        self.assertEqual(len(pilots), p["pilots_dl"]["value"])
        self.assertEqual(len(ctrl), p["control_sc"]["value"])
        self.assertEqual(len(clusters), p["clusters_dl"]["value"])
        self.assertEqual(len(pa.ul_active_bins()), p["ul_active_bins"]["value"])
        self.assertEqual(len(pa.ul_slots()), p["ul_slots"]["value"])

    def test_dl_10pair_100_frames(self):
        p = load_params()
        scs_mhz = p["scs"]["value"] / 1e6
        min_sep_bins = float("inf")
        visited = {pair: set() for pair in range(10)}
        unique_pilots = set()
        for s in range(8):
            unique_pilots.update(pa.dl_pilots_for_symbol(s))
        self.assertEqual(len(unique_pilots), p["dl_pilot_unique_per_frame"]["value"])
        partitions = [pa.dl_partition(s) for s in range(8)]
        for n in range(800):
            pilots, ctrl, clusters = partitions[n % 8]
            forbidden = set(pilots) | set(ctrl)
            centers = [sum(c) / 4.0 for c in clusters]
            alloc = pa.dl_assign_10pair(n)
            seen = []
            for pair, js in alloc.items():
                self.assertEqual(len(js), 4)
                visited[pair].update(js)
                seen.extend(js)
                for j in js:
                    self.assertTrue(forbidden.isdisjoint(clusters[j]))
                for i in range(len(js)):
                    for k in range(i + 1, len(js)):
                        min_sep_bins = min(min_sep_bins, abs(centers[js[i]] - centers[js[k]]))
            self.assertEqual(sorted(seen), list(range(40)))
        self.assertEqual(min_sep_bins, p["dl_min_sep_10pair_bins"]["value"])
        self.assertAlmostEqual(min_sep_bins * scs_mhz, p["dl_min_sep_10pair_mhz"]["value"])
        # Full 40-cluster rotation in 10 consecutive symbols
        rot = {pair: set() for pair in range(10)}
        for n in range(p["dl_rotation_syms_10pair"]["value"]):
            for pair, js in pa.dl_assign_10pair(n).items():
                rot[pair].update(js)
        for pair in range(10):
            self.assertEqual(rot[pair], set(range(40)))
        # Narrowband 1-cluster erasure across 8-symbol frame <= 1/32
        for j_bad in range(40):
            hits = {pair: 0 for pair in range(10)}
            for s in range(8):
                for pair, js in pa.dl_assign_10pair(s).items():
                    if j_bad in js:
                        hits[pair] += 1
            self.assertLessEqual(max(hits.values()) / 32.0, float(p["nb_erasure_max_10pair"]["value"]))

    def test_dl_8pair_100_frames(self):
        p = load_params()
        scs_mhz = p["scs"]["value"] / 1e6
        partitions = [pa.dl_partition(s) for s in range(8)]
        min_sep_bins = float("inf")
        for n in range(800):
            pilots, ctrl, clusters = partitions[n % 8]
            forbidden = set(pilots) | set(ctrl)
            centers = [sum(c) / 4.0 for c in clusters]
            alloc = pa.dl_assign_8pair(n)
            seen = []
            for pair, js in alloc.items():
                self.assertEqual(len(js), 5)
                seen.extend(js)
                for j in js:
                    self.assertTrue(forbidden.isdisjoint(clusters[j]))
                for i in range(len(js)):
                    for k in range(i + 1, len(js)):
                        min_sep_bins = min(min_sep_bins, abs(centers[js[i]] - centers[js[k]]))
            self.assertEqual(sorted(seen), list(range(40)))
        self.assertEqual(min_sep_bins, p["dl_min_sep_8pair_bins"]["value"])
        self.assertAlmostEqual(min_sep_bins * scs_mhz, p["dl_min_sep_8pair_mhz"]["value"])
        # Frame-aligned within-frame 40-cluster completeness across all 100 frames
        for f in range(100):
            rot = {pair: set() for pair in range(8)}
            for s in range(p["dl_rotation_syms_8pair"]["value"]):
                for pair, js in pa.dl_assign_8pair(8 * f + s).items():
                    rot[pair].update(js)
            for pair in range(8):
                self.assertEqual(rot[pair], set(range(40)))
        # Arbitrary straddling 8-symbol windows cannot all be complete when P=8 and cross-frame rotation holds
        straddling_failures = sum(
            1
            for start in range(800 - 7)
            if not all(
                len({j for k in range(8) for j in pa.dl_assign_8pair(start + k)[pair]}) == 40
                for pair in range(8)
            )
        )
        self.assertGreater(straddling_failures, 0)
        for j_bad in range(40):
            hits = {pair: 0 for pair in range(8)}
            for s in range(8):
                for pair, js in pa.dl_assign_8pair(s).items():
                    if j_bad in js:
                        hits[pair] += 1
            self.assertLessEqual(max(hits.values()) / 40.0, float(p["nb_erasure_max_8pair"]["value"]))
        # PREREQ-1 cross-frame owner-rotation gate: at fixed symbol s across 8 frames, 8/8 distinct owners
        for s in range(8):
            owners_at_s = {pair: set() for pair in range(8)}
            for f in range(p["dl_cross_frame_rot_8pair"]["value"]):
                alloc = pa.dl_assign_8pair(8 * f + s)
                for pair, js in alloc.items():
                    owners_at_s[pair].update(js)
            for pair in range(8):
                self.assertEqual(owners_at_s[pair], set(range(40)))
        # Static-interferer symbol-position max share across 100 frames (100% -> 13%)
        max_sym_share = 0.0
        for j_bad in range(40):
            for pair in range(8):
                sym_hits = [0] * 8
                for f in range(100):
                    for s in range(8):
                        if j_bad in pa.dl_assign_8pair(8 * f + s)[pair]:
                            sym_hits[s] += 1
                max_sym_share = max(max_sym_share, max(sym_hits) / sum(sym_hits))
        self.assertLessEqual(max_sym_share, 0.15)

    def test_ul_6mic_100_frames_and_dc_gap(self):
        p = load_params()
        scs_mhz = p["scs"]["value"] / 1e6
        slots = pa.ul_slots()
        centers = [sum(slot[:5]) / 5.0 for slot in slots]
        # Nulled DC bin 0 between slot 14 and slot 15
        self.assertEqual(slots[14], [-6, -5, -4, -3, -2, -1])
        self.assertEqual(slots[15], [1, 2, 3, 4, 5, 6])
        self.assertEqual(centers[15] - centers[14], p["ul_dc_gap_bins"]["value"])
        self.assertAlmostEqual((centers[15] - centers[14]) * scs_mhz, p["ul_dc_gap_mhz"]["value"])
        min_sep_bins = float("inf")
        for u in range(500):
            alloc = pa.ul_assign_6mic(u)
            seen = []
            for mic, ks in alloc.items():
                self.assertEqual(len(ks), 5)
                seen.extend(ks)
                for i in range(len(ks)):
                    for j in range(i + 1, len(ks)):
                        min_sep_bins = min(min_sep_bins, abs(centers[ks[i]] - centers[ks[j]]))
            self.assertEqual(sorted(seen), list(range(30)))
        self.assertEqual(min_sep_bins, p["ul_min_sep_bins"]["value"])
        self.assertAlmostEqual(min_sep_bins * scs_mhz, p["ul_min_sep_mhz"]["value"])


if __name__ == "__main__":
    unittest.main()
