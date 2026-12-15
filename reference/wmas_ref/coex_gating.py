"""2.4 GHz coexistence gating reference model (spec A §8, D §9.3 / M2-COEX-1).

Computes `mesh_tx_enable(phase, mode, device)` over the 4,800-sample TDD superframe
with a 2-sample setup margin ahead of each device's UHF RX window.

ASSUMPTION: `phase` is the 0-indexed sample counter within the 4,800-sample superframe
(`0..4799`); the exact 4-bit hardware bus encoding of `tdd_phase[3:0]` is deferred to M2 RTL.
"""
from __future__ import annotations

SUPERFRAME_SAMPLES = 4800
SETUP_MARGIN_SAMPLES = 2

# Inclusive sample ranges [start, end] where UHF RX is active for each device/mode
UHF_RX_WINDOWS: dict[tuple[str, str], tuple[int, int]] = {
    ("beltpack", "baseline"): (0, 2483),
    ("beltpack", "extended_rx"): (0, 2483),
    ("mic", "baseline"): (0, 275),
    ("mic", "extended_rx"): (0, 2483),
    ("base", "baseline"): (2814, 4469),
    ("base", "extended_rx"): (2814, 4469),
}


def _normalize_mode(mode: str) -> str:
    if mode in ("baseline", "d7_baseline", "10pair", "8pair"):
        return "baseline"
    if mode in ("extended_rx", "d7_extended"):
        return "extended_rx"
    raise ValueError(f"unsupported mode '{mode}'")


def is_uhf_rx_active(phase: int, mode: str, device: str) -> bool:
    """Return True if `device` has UHF RX active at superframe sample `phase`."""
    if not 0 <= phase < SUPERFRAME_SAMPLES:
        raise ValueError(f"phase {phase} out of range [0, {SUPERFRAME_SAMPLES - 1}]")
    key = (device, _normalize_mode(mode))
    if key not in UHF_RX_WINDOWS:
        raise ValueError(f"unsupported device '{device}'")
    lo, hi = UHF_RX_WINDOWS[key]
    return lo <= phase <= hi


def mesh_tx_enable(phase: int, mode: str, device: str) -> bool:
    """Return True iff 2.4 GHz TX is permitted at superframe sample `phase` (blanked during UHF RX + 2-sample setup)."""
    if not 0 <= phase < SUPERFRAME_SAMPLES:
        raise ValueError(f"phase {phase} out of range [0, {SUPERFRAME_SAMPLES - 1}]")
    key = (device, _normalize_mode(mode))
    if key not in UHF_RX_WINDOWS:
        raise ValueError(f"unsupported device '{device}'")
    lo, hi = UHF_RX_WINDOWS[key]
    for offset in range(SETUP_MARGIN_SAMPLES + 1):
        probe = (phase + offset) % SUPERFRAME_SAMPLES
        if lo <= probe <= hi:
            return False
    return True


def boundary_vectors() -> list[tuple[int, str, str, bool]]:
    """Boundary sample vectors covering RX edges and 2-sample setup margins."""
    return [
        # Beltpack: RX [0..2483], setup [4798, 4799] -> TX enabled [2484..4797]
        (4797, "baseline", "beltpack", True),
        (4798, "baseline", "beltpack", False),
        (4799, "baseline", "beltpack", False),
        (0, "baseline", "beltpack", False),
        (2483, "baseline", "beltpack", False),
        (2484, "baseline", "beltpack", True),
        # Mic baseline (D7 5.75%): RX [0..275], setup [4798, 4799] -> TX enabled [276..4797]
        (4797, "baseline", "mic", True),
        (4798, "baseline", "mic", False),
        (0, "baseline", "mic", False),
        (275, "baseline", "mic", False),
        (276, "baseline", "mic", True),
        # Mic extended_rx (D7 51.75%): RX [0..2483]
        (276, "extended_rx", "mic", False),
        (2484, "extended_rx", "mic", True),
        # Base station: RX [2814..4469], setup [2812, 2813] -> TX enabled [0..2811] & [4470..4799]
        (2811, "baseline", "base", True),
        (2812, "baseline", "base", False),
        (2813, "baseline", "base", False),
        (2814, "baseline", "base", False),
        (4469, "baseline", "base", False),
        (4470, "baseline", "base", True),
    ]
