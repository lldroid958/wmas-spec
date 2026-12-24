# Task 32 — Single-event CDC handshake

Read https://github.com/lldroid958/wmas-spec main only (baseline 52e17b3).
Use the supplied local snapshot. Read AGENTS.md and eco/BACKLOG.adoc Area 7.
No unmerged branches, sibling tasks, board data or top-level integration dependencies.
Read-only delivery. Do not write files, run commands, push or open PRs.
Return complete fenced file contents with exact paths for rtl/cdc_event.sv, tb/tb_cdc_event.sv, tb/test_cdc_event.py only.
Include usage and limitations in file comments. No edits to existing files or protected layers.
Tag every non-repo value or design assumption with # ASSUMPTION: inside a legal comment.
No YAML needed. If loading params/*.yaml, require all keys and fail on missing or invalid data with zero silent fallbacks (fallback_count == 0).

## Scope

Implement a synthesizable request/acknowledge toggle bridge for a stallable source. Accept only on src_valid && src_ready. Emit exactly one dst_pulse per accepted event. Synchronize each direction with ASYNC_REG chains. Document why unstallable frame_tick requires additional buffering.
Use portable SystemVerilog and local synchronous active-low resets. Require coordinated flush with both clocks running, stagger release, and document restart conditions. Do not depend on a reset bridge.
Test faster and slower destinations, offset clocks, sustained traffic, idle, mid-transfer flush and no phantom transfers after restart. Include self-checks, timeout and fatal errors. Python unittest must compile and run the bench in a temporary directory and check its success marker. No vendor libraries.

## Local verification after delivery

Report these as unrun. Maintainer runs from repository root.

```sh
python -m py_compile tb/test_cdc_event.py
python -m unittest discover -s tb -p test_cdc_event.py -v
iverilog -g2012 -s tb_cdc_event -o cdc_event.vvp rtl/cdc_event.sv tb/tb_cdc_event.sv
vvp cdc_event.vvp
python tools/derive_check.py
```
