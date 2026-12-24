# Task 34 — Vivado CDC report collection

Read https://github.com/lldroid958/wmas-spec main only (baseline 52e17b3).
Use the supplied local snapshot. Read AGENTS.md and eco/BACKLOG.adoc Area 7.
No unmerged branches, sibling tasks, board data or top-level integration dependencies.
Read-only delivery. Do not write files, run commands, push or open PRs.
Return complete fenced file contents with exact paths for tools/cdc_reports.tcl, tb/test_cdc_reports.py only.
Include usage and limitations in file comments. No edits to existing files or protected layers.
Tag every non-repo value or design assumption with # ASSUMPTION: inside a legal comment.
No YAML needed. If loading params/*.yaml, require all keys and fail on missing or invalid data with zero silent fallbacks (fallback_count == 0).

## Scope

Write a batch Tcl script accepting an existing synthesized checkpoint and output directory through argv. Open the checkpoint, verify clocks exist, collect detailed report_cdc and report_clock_interaction in separate fresh files, fail on invalid inputs, command errors or missing/empty outputs. Preserve diagnostics. Never add timing exceptions or infer signoff from command success. Use Python unittest with tclsh and mocked Vivado commands to exercise success and each failure including stale reports. Document real invocation with vivado -mode batch -source tools/cdc_reports.tcl -tclargs design.dcp reports and manual review of unsafe crossings.


## Local verification after delivery

Report these as unrun. Maintainer runs from repository root.

```sh
python -m py_compile tb/test_cdc_reports.py
python -m unittest discover -s tb -p test_cdc_reports.py -v
python tb/test_cdc_reports.py -v
python tools/derive_check.py
```
