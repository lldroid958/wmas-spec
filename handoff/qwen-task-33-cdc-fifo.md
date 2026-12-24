# Task 33 — Dual-clock sample FIFO

Read https://github.com/lldroid958/wmas-spec main only (baseline 52e17b3).
Use the supplied local snapshot. Read AGENTS.md and eco/BACKLOG.adoc Area 7.
No unmerged branches, sibling tasks, board data or top-level integration dependencies.
Read-only delivery. Do not write files, run commands, push or open PRs.
Return complete fenced file contents with exact paths for rtl/cdc_fifo.sv, tb/tb_cdc_fifo.sv, tb/test_cdc_fifo.py only.
Include usage and limitations in file comments. No edits to existing files or protected layers.
Tag every non-repo value or design assumption with # ASSUMPTION: inside a legal comment.
No YAML needed. If loading params/*.yaml, require all keys and fail on missing or invalid data with zero silent fallbacks (fallback_count == 0).

## Scope

Implement a synthesizable parameterized power-of-two FIFO for audio sample words. Use Gray pointers, ASYNC_REG chains and local full/empty flags. Reject illegal dimensions. Preserve output under backpressure. Scoreboard order, wraparound, simultaneous traffic, full and empty protection. Document physical Gray bus skew constraints without adding XDC.
Use portable SystemVerilog and local synchronous active-low resets. Require coordinated flush with both clocks running, stagger release, and document restart conditions. Do not depend on a reset bridge.
Test faster and slower destinations, offset clocks, sustained traffic, idle, mid-transfer flush and no phantom transfers after restart. Include self-checks, timeout and fatal errors. Python unittest must compile and run the bench in a temporary directory and check its success marker. No vendor libraries.

## Local verification after delivery

Report these as unrun. Maintainer runs from repository root.

```sh
python -m py_compile tb/test_cdc_fifo.py
python -m unittest discover -s tb -p test_cdc_fifo.py -v
iverilog -g2012 -s tb_cdc_fifo -o cdc_fifo.vvp rtl/cdc_fifo.sv tb/tb_cdc_fifo.sv
vvp cdc_fifo.vvp
python tools/derive_check.py
```
