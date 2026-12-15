"""Downlink Symbol 0 Zadoff-Chu (N_ZC = 184, n^2 form) sync sequence and DFT channel smoother (spec B §4.1, §10 / ECO v6.3-rev1.4)."""
from __future__ import annotations
import cmath, math

N_ZC = 184
N_FFT = 256
N_CP = 20


def zc_sequence(root: int, length: int = N_ZC) -> list[complex]:
    """Even-length Zadoff-Chu n^2 sequence x[n] = exp(-j * pi * root * n^2 / length), n = 0..length-1."""
    if math.gcd(root, length) != 1:
        raise ValueError(f"root {root} must be coprime to {length}")
    return [cmath.exp(-1j * math.pi * root * (n * n) / length) for n in range(length)]


def zc90_sequence(root: int) -> list[complex]:
    """Legacy N_ZC = 90 helper retained for UL Comb-6 (B §4.2)."""
    return zc_sequence(root, 90)


def dl_sync_time_symbol(root: int) -> list[complex]:
    """Map ZC-184 across full active band [-92..-1, +1..+92], take 256-IFFT, and prepend 20-sample CP."""
    seq = zc_sequence(root, N_ZC)
    grid = [0j] * N_FFT
    bins = list(range(-92, 0)) + list(range(1, 93))
    for val, b in zip(seq, bins):
        grid[b % N_FFT] = val
    # Normalized 256-point IFFT
    td = [
        sum(grid[k] * cmath.exp(2j * math.pi * k * n / N_FFT) for k in range(N_FFT)) / N_FFT
        for n in range(N_FFT)
    ]
    return td[-N_CP:] + td


def dl_dft_cp_smooth(active_bins: list[int], h_obs: list[complex], iters: int = 8) -> list[complex]:
    """Windowed-IFFT (DFT) CP-length channel smoother across [-92..-1, +1..+92].

    Uses iterative CP-window projection [0..N_CP-1] so nulled DC/guard bins do not smear
    the active-band frequency response.
    """
    obs = {b % N_FFT: v for b, v in zip(active_bins, h_obs)}
    grid = [obs.get(k, 0j) for k in range(N_FFT)]
    w_ifft = [[cmath.exp(2j * math.pi * k * n / N_FFT) / N_FFT for k in range(N_FFT)] for n in range(N_CP)]
    w_fft = [[cmath.exp(-2j * math.pi * k * n / N_FFT) for n in range(N_CP)] for k in range(N_FFT)]
    h_est_all = grid
    for it in range(iters):
        ht_win = [sum(grid[k] * w_ifft[n][k] for k in range(N_FFT)) for n in range(N_CP)]
        h_est_all = [sum(ht_win[n] * w_fft[k][n] for n in range(N_CP)) for k in range(N_FFT)]
        if it < iters - 1:
            grid = [obs[k] if k in obs else h_est_all[k] for k in range(N_FFT)]
    return [h_est_all[b % N_FFT] for b in active_bins]
