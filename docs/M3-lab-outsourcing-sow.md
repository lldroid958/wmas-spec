# WMAS Milestone M3 Fixed-Scope Bench RF & Clock Lab Statement of Work (SOW)

Document: M3-SOW-REV1 | Normative anchors: `spec/sections/e-verification.adoc` (§2, §4), `spec/sections/a-system.adoc` (§3, §6, §11, §13), `params/*.yaml` | Automated grader: `tools/grade_m3_lab_traces.py`

> **Release Gate Notice (`A §13`):** No custom PCB may be released for fabrication until Milestone M3 passes `D1`, `D6`, clock-discipline verification (`M3-CLK-1`), and 2.4 GHz coexistence desense (`M3-RF-1`).

---

## 1. Purpose, Scope & Normative Anchors

This Statement of Work defines a fixed-scope engineering engagement for an external RF/bench measurement lab (or qualified RF freelancer) to execute Milestone M3 characterization on WMAS evaluation hardware and deliver raw, SHA-256-indexed CSV datasets that pass `tools/grade_m3_lab_traces.py`.

All numeric acceptance gates are sourced strictly from `params/*.yaml` (zero silent fallbacks). Where a threshold is prose-only or placeholder pending test-house confirmation, it is explicitly marked **`ASSUMPTION`**.

| Parameter / Gate | Value | Source |
|---|---|---|
| UHF operating band (IMDA TS SRD Issue 1 Rev 3 sub-band 27d) | `614.00–698.00 MHz` | `params/system_requirements.yaml` (`RQ-14`) |
| TV channel / occupied BW | `8.0 MHz` / `6.90 MHz` | `params/phy_numerology.yaml` (`RQ-4`) |
| Max base UHF ERP / EIRP | `+17 dBm ERP` / `+19.15 dBm EIRP` | `params/system_requirements.yaml` (`RQ-15`) |
| Max 2.4 GHz mesh EIRP | `+20 dBm EIRP` | `params/system_requirements.yaml` (`RQ-16`) |
| Standby-slot minimum separation (Workbench / D §3.3, §5) | `>= 16.0 MHz` | `params/ctrl_plane.yaml` (`CTRL-12`) |
| Per-channel frame-loss target | `<= 1.0e-7` | `params/system_requirements.yaml` (`RQ-9`) |
| D2 venue RMS delay spread gate (`K = 0 dB`) | `<= 200 ns` | `params/link_budget.yaml` (`dl_est_tau_rms_max_ns`) |
| DL cluster BW (`4 * 37.5 kHz`) | `150.0 kHz` | `params/phy_numerology.yaml` |
| D2 90th-percentile cluster coherence | `>= 0.99` | `A §11 D2` prose (`ASSUMPTION`: not in `params/`) |
| SR-1 DL channel-estimator NMSE gate | `<= -33 dB` | `params/link_budget.yaml` |
| DL SINR DFT ceiling / nominal 50 m SNR | `33.3 dB` / `42.4 dB` | `params/link_budget.yaml` |
| Body-shadow loss | `15.0 dB` | `params/link_budget.yaml` |
| C6 outage event threshold / rate at `50 m` | `> 2 ms`, `<= 1 event/show-hour` | `params/system_requirements.yaml` |
| D6 PA ACLR margin over ETSI EN 300 422-1 mask | `>= 3.0 dB` (`45.0 dBc` adj. placeholder) | `A §11 D6` prose + `budget_rf_linearity.py` (`ASSUMPTION`) |
| Regime 1 TDD turnaround relock (inside `34.375 us` guard) | `<= 25 us` | `params/phy_numerology.yaml` |
| 2.4 GHz coexistence desense gate (blanking ON) | `< 1.0 dB` (strict) | `params/verif_gates.yaml` (`m3_desense_max_db`) |
| Reference clock / audio sample rate / Option B PLL | `40.000 MHz` / `48 kHz` / `2500/3` | `params/latency_budget.yaml` |
| Elastic buffer fast target / spec buffer | `0.050 ms` (`2.4 samp`) / `0.260 ms` (`12.48 samp`) | `params/latency_budget.yaml` |
| End-to-end audio latency limit (IEM & Mic) | `<= 3.00 ms` | `params/latency_budget.yaml` (`RQ-11/12`) |

> **Layer Reconciliation Note:** Informal project notes have referenced `12 MHz` standby separation; the normative repository value in `params/ctrl_plane.yaml` (`remap_standby_min_sep_mhz`), `params/reconciliation.yaml` (`CTRL-12`), `spec/sections/d-control-plane.adoc` §3.3/§5, and `reference/wmas_ref/ctrl_plane.py` is **`16.0 MHz`**. Test plans MUST use `16.0 MHz`.

---

## 2. Work Packages

### WP1 — `M3-RF-1` RF Link, Venue Sounding, Linearity, TDD & Coexistence

1. **Three-Condition PER vs. Physical RF Input SNR (`per.csv`)**
   - Test both `10pair` (16-QAM `R=3/4`) and `8pair` (16-QAM `R=2/3`, `PREREQ-1`) modes across `awgn`, `multipath` (up to `200 ns` RMS delay spread, `K = 0 dB`), and `multipath_shadow` (`15.0 dB` moving body shadow, `K -> 0 dB` collapse).
   - Capture `10^-4`–`10^-5` error-bearing anchor points (at least 2 points per faded regime with `0 < PER < 0.5`) so `grade_m3_lab_traces.py` can extract `d_eff` (`SR-3`) and extrapolate to `dl_sinr_dft_ceiling_db` (`33.3 dB`), plus high-SNR zero-error frames verifying `<= 1.0e-7` target.
   - Record physical `est_nmse_db` from the DFT CP-windowed estimator (`ZC-184` Symbol 0 + `+2`-bin staggered pilots) for `SR-1` verification.
2. **D1/D2 Venue Sounding (`venue.csv`)**
   - Measure RMS delay spread `tau_rms_ns`, coherence bandwidth `B_c` (`kHz`), and 90th-percentile cluster coherence across representative live venues (club, theater, arena floor).
   - Include at least one lower-band carrier test (`614–620.875 MHz`, e.g., `618.0 MHz`) to document `RK-7` 4th-harmonic behavior separately from the clean mid-band anchor (`650.0 MHz`).
3. **D6 PA ACLR vs. ETSI EN 300 422-1 Mask (`aclr.csv`)**
   - Drive the actual `6.90 MHz` occupied / `8.0 MHz` raster OFDM waveform at rated IMDA 27d output (`<= +17 dBm ERP / +19.15 dBm EIRP`).
   - Measure adjacent (`+/- 8.0 MHz`) and alternate (`+/- 16.0 MHz`) ACLR both with and without CFR (`cfr_enabled` flag). Note exact mask limits cited from ETSI EN 300 422-1 in `mask_limit_dbc`.
4. **Regime 1 TDD Turnaround Distribution (`turnaround.csv`)**
   - Measure base TX-to-RX and RX-to-TX RF envelope settle times (10%–90% amplitude + EVM/phase lock) across temperature/frequency sweeps with retained calibration (`cal_retained=true`). Submit Regime 2/3 Fast-Lock recall rows in the same file (clearly tagged `regime=2` / `3`) for characterization.
5. **2.4 GHz Coexistence Desense (`coex.csv`)**
   - Measure UHF receiver noise-floor rise (`desense_db`) with the co-located `nRF52840 + nRF21540` mesh (`<= +20 dBm EIRP`) and an external Quad-Link 2.4-A/B FHSS interferer (`5.40 MHz` OBW, 7+8 channels in `2400.0–2483.5 MHz`) for `base`, `beltpack`, and `mic` device classes with `blanking_enabled=true` and `false` (baseline comparison).
   - Include `RK-7` lower-band carrier (`618.0 MHz`) and mid-band carrier (`650.0 MHz`) test cases.
6. **Optional — C6 Correlated Show-Hour Outage Log (`outage.csv`)**
   - Record every outage event at `>= 50 m` (`d1_nominal_radius_m`) with exact duration (`ms`), total `show_hours`, and root cause (`shadowing`, `interference`, `hop`).

### WP2 — `M3-CLK-1` Clock Discipline & Elastic-Buffer Stability

- Measure drift (`ppm`), PTP offset (`ns`), `40.000 MHz` reference accuracy, elastic-buffer fill (`samples` @ `48 kHz`), slip event count, and `AD9361 CLKIN` integrated RMS phase jitter (`fs` RMS) for **Option A** (Base PTP GM), **Option B** (Broadway GM + `2500/3` PLL + jitter cleaner), and/or **Option D** (VCXO fallback).
- Submit **Option C** (free-running ASRC) negative-control measurements in a **separate** CSV file — the grader intentionally marks Option C as `FAIL` per `A §6.1`.
- Minimum recommended continuous soak duration: **>= 1 hour** per disciplined clock option (`ASSUMPTION`: not fixed in `params/`; ensures sufficient statistical coverage vs. the `2.5–13 s` free-running slip interval).

### WP3 — `M3-LAT-2` Empirical Group Delay & GAP-5 Closure

- Measure end-to-end glass-to-ear (`iem`) and capsule-to-Dante (`mic`) group delay via hardware impulse / oscilloscope markers across both `fast` and `spec` configurations.
- Break out exact measured contributions for `dante_in_ms`, `framing_cmfb_ms` (incl. `L=48` CMFB), `airtime_ms`, `enc_ms`, `dec_ms`, `cdc_fifo_ms`, `elastic_ms`, and `out_stage_ms` (`ES9038Q2M` DAC for IEM; Dante TX packetization for Mic).
- **GAP-5 (`LAT-16`) Deliverable:** Provide the empirical `mic/spec` `out_stage_ms` measurement so `grade_m3_lab_traces.py` closes the published negative implied `-0.028 ms` baseline anomaly (`params/reconciliation.yaml` `LAT-16`).

---

## 3. Required Instrumentation & Recommended Minimums

> Recommended instrument specs below marked `ASSUMPTION` are lab engineering minimums (not fixed in `params/*.yaml`).

| Instrument | Minimum Capability / Spec (`ASSUMPTION` where noted) | Work Package |
|---|---|---|
| RF Vector Signal Generator (VSG) | `400 MHz–3 GHz`, `>= 20 MHz` IBW, EVM floor `< -40 dB` (`ASSUMPTION`) | WP1 (PER, coex) |
| RF Vector Signal Analyzer / Spectrum Analyzer | `400 MHz–3 GHz`, ACLR dynamic range `>= 65 dB`, phase-noise option (`100 Hz–10 MHz` offset) (`ASSUMPTION`) | WP1 (ACLR, turnaround), WP2 (jitter) |
| Multipath Fading Channel Emulator (or FPGA TDL) | `>= 8` taps, `tau_rms` configurable `0–500 ns`, Rician `K` control (`0–15 dB`), time-varying shadow profile (`ASSUMPTION`) | WP1 (PER, D2) |
| Programmable RF Attenuators + Splitter/Combiner | `0–90 dB`, `0.25–0.5 dB` step, calibrated loss table across `614–698 MHz` and `2.4–2.5 GHz` (`ASSUMPTION`) | WP1 |
| Oscilloscope / Logic Analyzer | `>= 1 GHz` analog BW, `>= 5 GS/s`, `>= 4` channels for RF envelope + `tdd_phase[3:0]` + `mesh_tx_enable` (`ASSUMPTION`) | WP1 (turnaround), WP3 (LAT-2) |
| IEEE 1588 PTP Grandmaster + Dante Broadway Rig | Hardware timestamping, `48 kHz` word clock / PTPv1 interoperability | WP2, WP3 |
| Frequency Counter + GPSDO Reference | `10 MHz` OCXO/GPSDO lock, `<= 1e-10` Allan deviation at `1 s` (`ASSUMPTION`) | WP2 |
| Audio Analyzer (APx555-class or equivalent) | `48 kHz` / `24-bit` analog + Dante I/O, impulse/chirp group-delay resolution `<= 1 us` (`ASSUMPTION`) | WP3 |
| RF Shield Box / Anechoic Corner + Absorber | `>= 60 dB` external ambient isolation across `600–700 MHz` and `2.4 GHz` (`ASSUMPTION`) | WP1 (coex, noise floor) |

---

## 4. Test Fixtures & DUT Configuration

- **Base Station Rig:** `Zynq-7020` + `AD9361` eval board (`9.60 MSPS`), `Qorvo TQP7M9103` PA stage (`+29.5 dBm P1dB` class), `SAW/LNA` front end, `Dante Broadway` module, `nRF52840 + nRF21540` 2.4 GHz radio, `40.000 MHz` clock tree with Option B PLL + jitter-cleaner daughterboard.
- **IEM Beltpack Rig:** `Artix-7 35T` + `AD9364` + `SKY13351` diversity switch + `ES9038Q2M` + `OPA1622` output + `nRF52840`.
- **Handheld Mic Rig:** `PCM1865` ADC + `Artix-7 35T` + `AD9364` + SPDT/PIN limiter + `TQP3M9036` PA + `nRF52840`.
- **Body-Shadow Fixture:** Calibrated human-body phantom (or repeatable RF step attenuator profile matching `15.0 dB` mean loss, `K -> 0 dB` collapse for conducted PER runs; live performer walk-test only for venue D2 validation).
- **Coexistence Fixture:** Conducted RF combiner/attenuator bank modeling enclosure antenna isolation, plus optional radiated near-field fixture with identical chassis placement.
- **Cables & Pads:** Serialized coax cables with vector-network-analyzer S21 loss files (`.s2p`) recorded at `618 MHz`, `650 MHz`, `690 MHz`, and `2440 MHz` before measurements begin.

---

## 5. Exact CSV Schemas Expected by `tools/grade_m3_lab_traces.py`

General rules (enforced strictly; violations exit code `2`):
- UTF-8 encoding, comma-delimited, **exact header column names and order** below, header + >= 1 data row.
- No `NaN`, `+inf`, blanks, or unparseable tokens (only `per.csv` column `est_nmse_db` accepts `-inf` / `NA` for AWGN rows).
- Booleans accepted: `true`/`false`, `1`/`0`, `yes`/`no` (case-insensitive).

### 5.1 `--per-csv` (`M3-RF-1` PER vs. RF SNR)

Columns: `regime,mode,rf_snr_db,eff_sinr_db,est_nmse_db,ber,per,frames_run,frame_errors`

- `regime`: enum `{awgn, multipath, multipath_shadow}` (all 3 required for `PASS`)
- `mode`: enum `{10pair, 8pair}`
- `rf_snr_db`, `eff_sinr_db`: finite float (`dB`)
- `est_nmse_db`: finite float (`dB`), or `-inf`/`NA` on AWGN rows
- `ber`, `per`: float in `[0, 1]`; `|per - frame_errors/frames_run| <= 1e-6`
- `frames_run`: int `> 0`; `frame_errors`: int in `[0, frames_run]`

```csv
regime,mode,rf_snr_db,eff_sinr_db,est_nmse_db,ber,per,frames_run,frame_errors
awgn,10pair,18.0,17.9,-inf,1.2e-5,1.0e-4,100000,10
multipath,10pair,24.0,23.5,-42.0,2.0e-5,2.0e-4,100000,20
multipath_shadow,10pair,26.0,25.2,-39.5,1.5e-5,1.5e-4,100000,15
```

### 5.2 `--venue-csv` (`M3-RF-1` D1/D2 Venue Sounding)

Columns: `venue_id,link_id,carrier_mhz,tau_rms_ns,b_c_khz,coherence_corr_90pct`

- `carrier_mhz`: float in `[614.0, 698.0]` (`614–620.875` triggers RK-7 advisory)
- `tau_rms_ns`: float `> 0` (`<= 200.0` pass)
- `b_c_khz`: float `> 0` (`>= 150.0` pass)
- `coherence_corr_90pct`: float in `[0, 1]` (`>= 0.99` pass)

```csv
venue_id,link_id,carrier_mhz,tau_rms_ns,b_c_khz,coherence_corr_90pct
theater_a,L1,650.0,145.0,1379.3,0.994
```

### 5.3 `--aclr-csv` (`M3-RF-1` D6 PA ACLR)

Columns: `carrier_mhz,tx_power_erp_dbm,tx_power_eirp_dbm,offset_mhz,channel_bw_mhz,measured_aclr_dbc,mask_limit_dbc,cfr_enabled`

- `carrier_mhz`: float in `[614.0, 698.0]`
- `tx_power_erp_dbm` `<= 17.0`, `tx_power_eirp_dbm` `<= 19.15`
- `offset_mhz`: float (`MHz`), `channel_bw_mhz` `> 0`, `mask_limit_dbc` `> 0`
- `measured_aclr_dbc - mask_limit_dbc >= 3.0` (`dB`)

```csv
carrier_mhz,tx_power_erp_dbm,tx_power_eirp_dbm,offset_mhz,channel_bw_mhz,measured_aclr_dbc,mask_limit_dbc,cfr_enabled
650.0,16.8,18.95,8.0,8.0,49.2,45.0,true
```

### 5.4 `--turnaround-csv` (`M3-RF-1` Regime 1 TDD Turnaround)

Columns: `trial_id,regime,tx_to_rx_us,rx_to_tx_us,lo_freq_mhz,cal_retained`

- `regime`: enum `{1, 2, 3}` (at least one `regime=1` row required)
- `tx_to_rx_us`, `rx_to_tx_us`: float `>= 0` (for `regime=1`: `max <= 25.0` and `< 34.375`)
- `cal_retained`: bool (must be `true` for `regime=1`)

```csv
trial_id,regime,tx_to_rx_us,rx_to_tx_us,lo_freq_mhz,cal_retained
T01,1,18.4,19.1,650.0,true
```

### 5.5 `--coex-csv` (`M3-RF-1` 2.4 GHz Coexistence Desense)

Columns: `case_id,device_class,blanking_enabled,uhf_carrier_mhz,quadlink_ch,mesh_eirp_dbm,desense_db,noise_floor_dbm`

- `device_class`: enum `{base, beltpack, mic}`
- `blanking_enabled`: bool (at least one `true` row required)
- `mesh_eirp_dbm` `<= 20.0`; `desense_db >= 0.0` (for `blanking_enabled=true`: **strictly `< 1.0`**)

```csv
case_id,device_class,blanking_enabled,uhf_carrier_mhz,quadlink_ch,mesh_eirp_dbm,desense_db,noise_floor_dbm
C01,beltpack,true,650.0,2.4-B/ch5,18.0,0.42,-99.1
```

### 5.6 `--outage-csv` (Optional `M3-RF-1` C6 Show-Hour Outage Log)

Columns: `trial_id,distance_m,outage_duration_ms,show_hours,cause`

- `distance_m` `> 0`, `outage_duration_ms >= 0`, `show_hours > 0` (consistent per `trial_id`)
- Pass criterion at `distance_m >= 50.0`: events with `outage_duration_ms > 2.0` per show-hour `<= 1`

```csv
trial_id,distance_m,outage_duration_ms,show_hours,cause
S01,50.0,1.2,2.0,shadowing
```

### 5.7 `--clk-csv` (`M3-CLK-1` Clock Drift & Elastic Buffer)

Columns: `sample_idx,elapsed_s,clock_option,clk_ref_hz,ptp_offset_ns,drift_ppm,elastic_fill_samples,slip_events,ad9361_jitter_fs_rms`

- `elapsed_s`: non-negative, non-decreasing float (`s`)
- `clock_option`: enum `{A, B, C, D}` (`C` is prohibited and always `FAIL`s)
- `clk_ref_hz > 0`, `elastic_fill_samples >= 0`, `slip_events` int `>= 0` (must equal `0`), `ad9361_jitter_fs_rms >= 0`
- Pass: `|drift_ppm| <= 0.5` (`ASSUMPTION`), elastic fill & peak-to-peak excursion `<= 2.4` samples (`0.050 ms` target), Option B/D jitter `<= 500 fs` RMS (`ASSUMPTION`)

```csv
sample_idx,elapsed_s,clock_option,clk_ref_hz,ptp_offset_ns,drift_ppm,elastic_fill_samples,slip_events,ad9361_jitter_fs_rms
0,0.0,B,40000000.0,12.0,0.005,1.2,0,185.0
```

### 5.8 `--lat-csv` (`M3-LAT-2` Empirical Group Delay & GAP-5)

Columns: `path,mode,dante_in_ms,framing_cmfb_ms,airtime_ms,enc_ms,dec_ms,cdc_fifo_ms,elastic_ms,out_stage_ms,measured_total_ms`

- `path`: enum `{iem, mic}` (both required)
- `mode`: enum `{fast, spec, free_running}`
- All stage values & `measured_total_ms >= 0`; `|sum(stages) - measured_total_ms| <= 0.010 ms` (`ASSUMPTION`)
- Pass: `measured_total_ms <= 3.00 ms` and GAP-5 recomputed `total_mic_spec <= 3.00 ms`

```csv
path,mode,dante_in_ms,framing_cmfb_ms,airtime_ms,enc_ms,dec_ms,cdc_fifo_ms,elastic_ms,out_stage_ms,measured_total_ms
iem,spec,0.250,1.458,0.230,0.250,0.250,0.000,0.260,0.122,2.820
mic,spec,0.250,1.458,0.230,0.250,0.250,0.000,0.260,0.120,2.818
```

---

## 6. Deliverable Checklist & Acceptance Criteria

- [ ] Signed instrument calibration certificates (within 12 months) and `.s2p` cable/pad loss files.
- [ ] All 7 required CSV traces (`per.csv`, `venue.csv`, `aclr.csv`, `turnaround.csv`, `coex.csv`, `clk.csv`, `lat.csv`) plus optional `outage.csv`, with a `SHA256SUMS.txt` manifest.
- [ ] Raw analyzer screenshots (ACLR mask plot, phase-noise curve, TDD turnaround envelope, latency impulse response).
- [ ] Separate Option C (free-running ASRC) negative-control CSV (if requested for baseline documentation).
- [ ] Photos of conducted bench harness, body-shadow setup, and antenna isolation fixture.
- [ ] Signed lab summary report confirming **automated grader command passes with exit code 0**:

```powershell
python tools/grade_m3_lab_traces.py `
  --per-csv per.csv `
  --venue-csv venue.csv `
  --aclr-csv aclr.csv `
  --turnaround-csv turnaround.csv `
  --coex-csv coex.csv `
  --outage-csv outage.csv `
  --clk-csv clk.csv `
  --lat-csv lat.csv `
  --out-json build/m3_grade_report.json `
  --out-md build/m3_grade_report.md
```

- [ ] Grader JSON confirms `"fallback_count": 0` and `"overall_verdict": "PASS"` (or any `FAIL` is documented with root cause, waiver/ECO recommendation, and raw evidence — never altered in CSVs).

## 7. Out of Scope & Milestone Payment Template

- **Out of scope:** Custom PCB layout/fab, firmware/RTL redesign, formal IMDA regulatory certification filing (this SOW collects pre-certification engineering evidence only), and subjective D5 audio listening panels.
- **Suggested fixed-scope milestones** (`ASSUMPTION`: commercial split template):
  1. `20%` — Test-readiness review (calibrated fixtures, `.s2p` files, dry-run CSV format validation).
  2. `40%` — WP1 raw traces + screenshots (`M3-RF-1`).
  3. `25%` — WP2 + WP3 raw traces + GAP-5 closure report (`M3-CLK-1`, `M3-LAT-2`).
  4. `15%` — Final archive, `SHA256SUMS.txt`, and clean `grade_m3_lab_traces.py` ingest sign-off.
