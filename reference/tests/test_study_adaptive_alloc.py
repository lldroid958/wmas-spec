#!/usr/bin/env python3
import sys
import os
import unittest
import numpy as np
import subprocess
import json
import tempfile

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
REF_DIR = os.path.join(ROOT_DIR, 'reference')
if REF_DIR not in sys.path:
    sys.path.insert(0, REF_DIR)

from wmas_ref.phy_alloc import dl_assign_10pair, dl_assign_8pair
sys.path.insert(0, os.path.join(ROOT_DIR, 'tools'))
import study_adaptive_alloc as sim

class TestAdaptiveAllocation(unittest.TestCase):
    
    def test_exact_reuse_parity(self):
        # Verify 40 clusters partitioned cleanly with no collisions
        for mode in ['10pair', '8pair']:
            assign = dl_assign_10pair(0) if mode == '10pair' else dl_assign_8pair(0)
            all_clusters = []
            for p, clusters in assign.items():
                all_clusters.extend(clusters)
            self.assertEqual(len(all_clusters), 40)
            self.assertEqual(len(set(all_clusters)), 40)
            self.assertEqual(min(all_clusters), 0)
            self.assertEqual(max(all_clusters), 39)
            
    def test_flat_awgn_sanity(self):
        rng = np.random.default_rng(42)
        params = {'dl_snr_nominal_db': 42.4, 'dl_sinr_dft_ceiling_db': 33.3}
        # In flat AWGN, all policies should yield roughly the same effective SINR
        res_static = sim.run_trial(rng, '10pair', 'A', 1, params)
        res_mask = sim.run_trial(rng, '10pair', 'A', 2, params, K=4)
        res_mcs = sim.run_trial(rng, '10pair', 'A', 3, params)
        res_wf = sim.run_trial(rng, '10pair', 'A', 4, params)
        
        self.assertAlmostEqual(res_static['min_eff_sinr_db'], res_mask['min_eff_sinr_db'], delta=0.5)
        self.assertAlmostEqual(res_static['min_eff_sinr_db'], res_mcs['min_eff_sinr_db'], delta=0.5)
        self.assertAlmostEqual(res_static['min_eff_sinr_db'], res_wf['min_eff_sinr_db'], delta=0.5)
        
    def test_narrowband_interferer_monotonicity(self):
        params = {'dl_snr_nominal_db': 42.4, 'dl_sinr_dft_ceiling_db': 33.3}
        notch = [10, 11, 12] # 3 clusters notched
        res_static = sim.run_trial(np.random.default_rng(42), '10pair', 'C', 1, params, notch_clusters=notch)
        res_mask = sim.run_trial(np.random.default_rng(42), '10pair', 'C', 2, params, notch_clusters=notch, K=4)
        res_mcs = sim.run_trial(np.random.default_rng(42), '10pair', 'C', 3, params, notch_clusters=notch)
        
        # Adaptive policies should improve or match worst-pair SINR over static baseline on the same channel
        self.assertGreater(res_mask['min_eff_sinr_db'], res_static['min_eff_sinr_db'])
        self.assertGreaterEqual(res_mcs['min_eff_sinr_db'], res_static['min_eff_sinr_db'] - 0.1)
        
    def test_control_plane_bit_budget(self):
        # Policy 3 overhead should fit in 80 bits
        # Policy 4 overhead should exceed 80 bits (overflow flag)
        rng = np.random.default_rng(42)
        h_db = np.zeros(40)
        assign3, overhead3 = sim.policy_3_adaptive_mcs('10pair', h_db)
        assign4, overhead4 = sim.policy_4_waterfilling('10pair', h_db)
        
        self.assertLessEqual(overhead3, 80) # Fits in payload
        self.assertGreater(overhead4, 80)   # Exceeds single frame payload
        
    def test_deterministic_reproducibility(self):
        params = {'dl_snr_nominal_db': 42.4, 'dl_sinr_dft_ceiling_db': 33.3}
        rng1 = np.random.default_rng(123)
        r1 = sim.run_trial(rng1, '10pair', 'B', 2, params, tau_rms=200, K=4)
        rng2 = np.random.default_rng(123)
        r2 = sim.run_trial(rng2, '10pair', 'B', 2, params, tau_rms=200, K=4)
        self.assertEqual(r1['min_eff_sinr_db'], r2['min_eff_sinr_db'])
        
    def test_zero_yaml_fallback(self):
        # Just verifying the parser raises an error on bad lines
        bad_yaml = "key: {value: 1, unit: dB}\nbad line"
        with tempfile.NamedTemporaryFile(mode='w', delete=False) as f:
            f.write(bad_yaml)
            f.flush()
            with self.assertRaises(ValueError):
                sim.parse_wmas_yaml(f.name)
        os.unlink(f.name)
        
    def test_cli_smoke(self):
        # Quick CLI test
        with tempfile.TemporaryDirectory() as td:
            csv_out = os.path.join(td, "out.csv")
            json_out = os.path.join(td, "out.json")
            # Note: we run the module directly
            cmd = [sys.executable, os.path.join(ROOT_DIR, 'tools', 'study_adaptive_alloc.py'), 
                   '--mode', '10pair', '--quick', '--out-csv', csv_out, '--out-json', json_out]
            res = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, msg=res.stderr)
            self.assertTrue(os.path.exists(csv_out))
            self.assertTrue(os.path.exists(json_out))
            with open(json_out, 'r') as f:
                data = json.load(f)
                self.assertGreater(len(data), 0)

if __name__ == '__main__':
    unittest.main()
