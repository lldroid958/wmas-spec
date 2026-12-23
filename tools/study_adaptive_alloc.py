#!/usr/bin/env python3
"""Adaptive Frequency & Resource Allocation Trade-Study Simulator."""
from __future__ import annotations
import sys
import os
import re
import ast
import argparse
import csv
import json
import numpy as np

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REF_DIR = os.path.join(ROOT_DIR, 'reference')
if REF_DIR not in sys.path:
    sys.path.insert(0, REF_DIR)

from wmas_ref.phy_alloc import dl_partition, dl_assign_10pair, dl_assign_8pair

def parse_wmas_yaml(filepath):
    params = {}
    fallback_count = 0
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            m = re.match(r'^([a-zA-Z0-9_]+):\s*\{value:\s*(.+)', line)
            if m:
                key = m.group(1)
                rest = m.group(2)
                m_end = re.search(r',\s*unit:|,\s*spec:|\s*\}', rest)
                if m_end:
                    raw_val = rest[:m_end.start()].strip()
                else:
                    raw_val = rest.strip()
                
                if raw_val.startswith('['):
                    val = ast.literal_eval(raw_val)
                elif raw_val.startswith('"') or raw_val.startswith("'"):
                    val = raw_val.strip("'\"")
                else:
                    try:
                        val = int(raw_val) if '.' not in raw_val else float(raw_val)
                    except ValueError:
                        val = raw_val
                params[key] = val
            else:
                fallback_count += 1
    if fallback_count > 0:
        raise ValueError(f"YAML parse failed for {filepath}, {fallback_count} unparseable lines.")
    return params

def generate_channel_A(rng):
    return np.ones(40)

def generate_channel_B(rng, tau_rms_ns):
    fs = 9600000.0
    dt = 1.0 / fs
    tau_rms = tau_rms_ns * 1e-9
    max_delay_samples = int(5 * tau_rms * fs)
    if max_delay_samples < 1: max_delay_samples = 1
    
    h_time = np.zeros(max_delay_samples + 1, dtype=complex)
    for i in range(max_delay_samples + 1):
        t = i * dt
        power = np.exp(-t / tau_rms)
        # ASSUMPTION: Exponential PDP TDL channel mapped to 256-pt FFT
        h_time[i] = (rng.standard_normal() + 1j * rng.standard_normal()) * np.sqrt(power)
        
    h_freq = np.fft.fft(h_time, n=256)
    _, _, clusters = dl_partition(0)
    cluster_gains = np.zeros(40)
    for j, c in enumerate(clusters):
        gains = np.mean(np.abs(h_freq[[b % 256 for b in c]])**2)
        cluster_gains[j] = gains
    return np.sqrt(cluster_gains)

def generate_channel_C(rng, tau_rms_ns, notch_clusters):
    h = generate_channel_B(rng, tau_rms_ns)
    for c in notch_clusters:
        if 0 <= c < 40:
            h[c] *= 0.1
    return h

def generate_channel_D(rng, pair_distances, n_pairs=10):
    h = np.zeros((n_pairs, 40))
    for p in range(n_pairs):
        d = pair_distances[p % len(pair_distances)]
        rayleigh = np.sqrt(rng.exponential(1.0))
        h[p, :] = rayleigh / d
    return h

def get_cluster_subcarrier_sinrs(h_clusters_amp, snr_linear, sinr_ceiling_linear, n_pairs=10):
    if h_clusters_amp.ndim == 1:
        h_mat = np.broadcast_to(h_clusters_amp[None, :], (n_pairs, 40))
    else:
        h_mat = h_clusters_amp
    s_lin = np.minimum((h_mat ** 2) * snr_linear, sinr_ceiling_linear)
    # ASSUMPTION: Flat fading within a cluster and hard SINR ceiling from EVM/NMSE
    sinrs = np.broadcast_to(s_lin[:, None, :, None], (n_pairs, 8, 40, 4)).copy()
    return sinrs

def compute_eff_sinr(pair_idx, pair_clusters, cluster_subcarrier_sinrs_linear, beta=2.0):
    if not pair_clusters:
        return 0.0
    sinrs = np.array([
        cluster_subcarrier_sinrs_linear[pair_idx, c // 40, c % 40, sc]
        for c in pair_clusters
        for sc in range(4)
    ], dtype=float)
    # ASSUMPTION: EESM mapping with fixed beta=2.0 using log-sum-exp to prevent float64 underflow at high SNR
    scaled = sinrs / beta
    m = np.min(scaled)
    eff_sinr = beta * (m - np.log(np.mean(np.exp(-(scaled - m)))))
    return float(eff_sinr)

def policy_1_static(mode, n_sym=0):
    if mode == '10pair':
        assignment = dl_assign_10pair(n_sym)
    else:
        assignment = dl_assign_8pair(n_sym)
    
    flat_assign = {}
    for p, clusters in assignment.items():
        flat_assign[p] = [c + s*40 for s in range(8) for c in clusters]
    return flat_assign, 0

def policy_2_masking(mode, cluster_sinrs_db, K):
    P = 10 if mode == '10pair' else 8
    sorted_clusters = np.argsort(cluster_sinrs_db)
    blacklisted = set(sorted_clusters[:K])
    
    valid_clusters = [c for c in range(40) if c not in blacklisted]
    pool = []
    for s in range(8):
        pool.extend([c + s*40 for c in valid_clusters])
        
    assignment = {p: [] for p in range(P)}
    for i, c in enumerate(pool):
        p = i % P
        assignment[p].append(c)
        
    return assignment, 40

def policy_3_adaptive_mcs(mode, cluster_sinrs_db):
    P = 10 if mode == '10pair' else 8
    
    baseline_assign = dl_assign_10pair(0) if mode == '10pair' else dl_assign_8pair(0)
    pair_sinrs_db = []
    for p in range(P):
        clusters = baseline_assign[p]
        avg_sinr = np.mean([cluster_sinrs_db[c] for c in clusters])
        pair_sinrs_db.append(avg_sinr)
        
    req_clusters = []
    for s in pair_sinrs_db:
        # ASSUMPTION: MCS thresholds: >=18dB for 16-QAM r=3/4 (32 clusters), >=14dB for 16-QAM r=2/3 (36 clusters), >=8dB for QPSK r=3/4 (64 clusters)
        if s >= 18.0: req_clusters.append(32)
        elif s >= 14.0: req_clusters.append(36)
        elif s >= 8.0: req_clusters.append(64)
        else: req_clusters.append(999)
            
    sorted_pairs = np.argsort(-np.array(pair_sinrs_db))
    pool_sinrs = np.tile(cluster_sinrs_db, 8)
    pool_indices = np.argsort(-pool_sinrs)
    
    assignment = {p: [] for p in range(P)}
    active_reqs = {}
    total_assigned = 0
    for p_idx in sorted_pairs:
        req = req_clusters[p_idx]
        if total_assigned + req <= 320:
            active_reqs[p_idx] = req
            total_assigned += req

    # Distribute best clusters round-robin across active pairs so notched clusters are not concentrated on one victim pair
    idx = 0
    while idx < total_assigned:
        for p_idx in sorted_pairs:
            if p_idx in active_reqs and len(assignment[p_idx]) < active_reqs[p_idx]:
                assignment[p_idx].append(int(pool_indices[idx]))
                idx += 1
            
    overhead_bits = 10 + P * 2
    return assignment, overhead_bits

def policy_4_waterfilling(mode, cluster_sinrs_db):
    P = 10 if mode == '10pair' else 8
    req = 32
    
    pool_sinrs = np.tile(cluster_sinrs_db, 8)
    pool_indices = np.argsort(-pool_sinrs)
    
    assignment = {p: [] for p in range(P)}
    total_assigned = 0
    
    for p in range(P):
        if total_assigned + req <= 320:
            assignment[p] = pool_indices[total_assigned : total_assigned + req].tolist()
            total_assigned += req
        else:
            assignment[p] = []
            
    overhead_bits = P * req * 9
    return assignment, overhead_bits

def run_trial(rng, mode, channel_type, policy, params, tau_rms=200, K=4, notch_clusters=None, pair_distances=None):
    n_pairs = 10 if mode == '10pair' else 8
    snr_linear = 10 ** (params['dl_snr_nominal_db'] / 10.0)
    sinr_ceiling_linear = 10 ** (params['dl_sinr_dft_ceiling_db'] / 10.0)
    
    if channel_type == 'A':
        h_amp = generate_channel_A(rng)
    elif channel_type == 'B':
        h_amp = generate_channel_B(rng, tau_rms)
    elif channel_type == 'C':
        h_amp = generate_channel_C(rng, tau_rms, notch_clusters or [10, 11, 12])
    elif channel_type == 'D':
        h_amp = generate_channel_D(rng, pair_distances or [1.0, 1.2, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0], n_pairs=n_pairs)
    else:
        raise ValueError(f"Unknown channel type {channel_type}")
        
    sinrs_lin = get_cluster_subcarrier_sinrs(h_amp, snr_linear, sinr_ceiling_linear, n_pairs=n_pairs)
    cluster_sinrs_db = 10 * np.log10(np.maximum(np.mean(sinrs_lin, axis=(0, 1, 3)), 1e-10))
    
    if policy == 1:
        assign, overhead = policy_1_static(mode)
    elif policy == 2:
        assign, overhead = policy_2_masking(mode, cluster_sinrs_db, K)
    elif policy == 3:
        assign, overhead = policy_3_adaptive_mcs(mode, cluster_sinrs_db)
    elif policy == 4:
        assign, overhead = policy_4_waterfilling(mode, cluster_sinrs_db)
        
    eff_sinrs = []
    for p in range(n_pairs):
        eff_sinrs.append(compute_eff_sinr(p, assign[p], sinrs_lin))
        
    eff_sinrs_db = 10 * np.log10(np.maximum(eff_sinrs, 1e-10))
    min_eff_sinr = np.min(eff_sinrs_db)
    
    # ASSUMPTION: CSI feedback delay = 1 frame = 0.50 ms
    csi_delay_ms = 0.0 if policy == 1 else 0.50
    
    active_clusters = sum(len(assign[p]) for p in assign)
    # ASSUMPTION: RX power proxy proportional to active clusters decoded per frame
    rx_power_proxy = active_clusters / 320.0
    
    return {
        'min_eff_sinr_db': float(min_eff_sinr),
        'overhead_bits': overhead,
        'csi_delay_ms': csi_delay_ms,
        'rx_power_proxy': float(rx_power_proxy),
        'active_pairs': sum(1 for p in assign if len(assign[p]) > 0)
    }

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['all', '10pair', '8pair'], default='all')
    parser.add_argument('--quick', action='store_true')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--trials', type=int, default=10)
    parser.add_argument('--out-csv', type=str)
    parser.add_argument('--out-json', type=str)
    args = parser.parse_args()
    
    params_phy = parse_wmas_yaml(os.path.join(ROOT_DIR, 'params/phy_numerology.yaml'))
    params_lb = parse_wmas_yaml(os.path.join(ROOT_DIR, 'params/link_budget.yaml'))
    params_cp = parse_wmas_yaml(os.path.join(ROOT_DIR, 'params/ctrl_plane.yaml'))
    params_lat = parse_wmas_yaml(os.path.join(ROOT_DIR, 'params/latency_budget.yaml'))
    
    params = {**params_phy, **params_lb, **params_cp, **params_lat}
    
    modes = ['10pair', '8pair'] if args.mode == 'all' else [args.mode]
    channels = ['A', 'B', 'C', 'D']
    policies = [1, 2, 3, 4]
    
    trials = 2 if args.quick else args.trials
    rng = np.random.default_rng(args.seed)
    
    results = []
    for mode in modes:
        for ch in channels:
            for pol in policies:
                for t in range(trials):
                    res = run_trial(rng, mode, ch, pol, params)
                    res['mode'] = mode
                    res['channel'] = ch
                    res['policy'] = pol
                    res['trial'] = t
                    results.append(res)
                    
    if args.out_csv:
        with open(args.out_csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=results[0].keys())
            w.writeheader()
            w.writerows(results)
            
    if args.out_json:
        with open(args.out_json, 'w') as f:
            json.dump(results, f, indent=2)
            
    print(f"Completed {len(results)} trial runs.")

if __name__ == '__main__':
    main()
