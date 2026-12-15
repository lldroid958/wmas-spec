"""Deterministic DL/UL subcarrier and cluster/slot allocation (spec B §5-7 / ECO v6.3-rev1.4)."""
from __future__ import annotations

DL_PILOTS = tuple(sorted(s * k for s in (-1, 1) for k in (6, 19, 32, 45, 58, 71, 84)))
DL_PILOT_STAGGER_STEP = 2


def dl_active_bins() -> list[int]:
    """Return the 184 active DL FFT bin indices [-92..-1, +1..+92]."""
    return [b for b in range(-92, 93) if b != 0]


def dl_pilots_for_symbol(s: int = 0) -> list[int]:
    """Return sorted 14 pilot FFT bins for DL data symbol s in 0..7 (+2 active bins/sym mod 184)."""
    active = dl_active_bins()
    base_idx = [active.index(b) for b in DL_PILOTS]
    offset = DL_PILOT_STAGGER_STEP * (s % 8)
    return sorted(active[(idx + offset) % len(active)] for idx in base_idx)


def dl_partition(s: int = 0) -> tuple[list[int], list[int], list[list[int]]]:
    """Return (pilot_bins, control_bins, data_clusters) for DL data symbol s (0..7)."""
    active = dl_active_bins()
    pilots = dl_pilots_for_symbol(s)
    pilot_set = set(pilots)
    non_pilot = [b for b in active if b not in pilot_set]
    ctrl = [non_pilot[8 + 17 * k] for k in range(10)]
    ctrl_set = set(ctrl)
    data = [b for b in non_pilot if b not in ctrl_set]
    clusters = [data[4 * j : 4 * j + 4] for j in range(40)]
    return pilots, ctrl, clusters


def dl_assign_10pair(n: int) -> dict[int, list[int]]:
    """Map global DL symbol index n = 8*f + s to {pair p: [cluster indices]} (Mode 0)."""
    out: dict[int, list[int]] = {p: [] for p in range(10)}
    for j in range(40):
        q, r = divmod(j, 10)
        p = (r + n + q) % 10
        out[p].append(j)
    return out


def dl_assign_8pair(n: int) -> dict[int, list[int]]:
    """Map global DL symbol index n = 8*f + s to {pair p: [cluster indices]} (Mode 1, PREREQ-1).

    Uses explicit frame term j(p, f, s, b) = 8*b + ((p + s + f) mod 8) so cross-frame owner
    rotation completes every 8 frames rather than locking at period 1.
    """
    f, s = divmod(n, 8)
    return {p: [8 * b + ((p + s + f) % 8) for b in range(5)] for p in range(8)}


def ul_active_bins() -> list[int]:
    """Return the 180 active UL FFT bin indices [-90..-1, +1..+90]."""
    return [b for b in range(-90, 91) if b != 0]


def ul_slots() -> list[list[int]]:
    """Partition 180 UL bins into 30 contiguous 6-bin slots (5 data + 1 guard)."""
    bins = ul_active_bins()
    return [bins[6 * k : 6 * k + 6] for k in range(30)]


def ul_assign_6mic(u: int) -> dict[int, list[int]]:
    """Map global UL symbol index u = 5*f + t to {mic m: [slot indices]}."""
    return {m: [6 * q + ((m - u - q) % 6) for q in range(5)] for m in range(6)}
