"""Downlink Symbol 0 Zadoff-Chu (N_ZC = 90, n^2 form) sync sequence (spec B §4.1 / v6.3 §4.1)."""
from __future__ import annotations
import cmath, math

N_ZC = 90
N_FFT = 256
N_CP = 20


def zc90_sequence(root: int) -> list[complex]:
    """Even-length Zadoff-Chu n^2 sequence x[n] = exp(-j * pi * root * n^2 / 90), n = 0..89."""
    if math.gcd(root, N_ZC) != 1:
        raise ValueError(f"root {root} must be coprime to {N_ZC}")
    return [cmath.exp(-1j * math.pi * root * (n * n) / N_ZC) for n in range(N_ZC)]


def dl_sync_time_symbol(root: int) -> list[complex]:
    """Map ZC-90 symmetrically onto bins [-45..-1, +1..+45], take 256-IFFT, and prepend 20-sample CP."""
    seq = zc90_sequence(root)
    grid = [0j] * N_FFT
    bins = list(range(-45, 0)) + list(range(1, 46))
    for val, b in zip(seq, bins):
        grid[b % N_FFT] = val
    # Normalized 256-point IFFT
    td = [
        sum(grid[k] * cmath.exp(2j * math.pi * k * n / N_FFT) for k in range(N_FFT)) / N_FFT
        for n in range(N_FFT)
    ]
    return td[-N_CP:] + td
