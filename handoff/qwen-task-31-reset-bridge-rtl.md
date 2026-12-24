# Qwen Task 31 - Per-clock reset bridge (Area 7)

Read https://github.com/lldroid958/wmas-spec on main only.
Record the main SHA you inspected.
Use eco/BACKLOG.adoc Area 7 for intent and tb/lex_mic_endpoint.mk for simulator conventions.
No unmerged branches or sibling tasks are dependencies.
Read-only delivery only. Return the complete contents of the four files below in labelled code blocks, with test results and assumptions.
Do not push, open a PR, or edit existing files, spec, params, reference, freeze, generated outputs or JSON.

## Prototype contract

- rtl/reset_bridge.sv - synthesizable SystemVerilog module reset_bridge with inputs clk, por_n, pll_locked and output rst_n.
- # ASSUMPTION: For this prototype use a fixed two-stage release pipeline and active-high lock. The integrator supplies clean reset sources meeting device minimum pulse widths.
- Clear both stages asynchronously whenever por_n is low or pll_locked is low, including with clk stopped. Shift in ones only on rising edges when both inputs are healthy. Drive rst_n directly from the last stage. It rises just after the second healthy edge. A synchronous consumer first runs on the third edge.
- Mark the pipeline with ASYNC_REG = "TRUE". No gated clocks, initial-state dependency, vendor simulation libraries or logic between stages. Use one instance per destination clock. Document that assertion is asynchronous and that synchronous consumers need a clock edge to observe reset. Flag any integration concern for human review.
- tb/tb_reset_bridge.sv - instantiate two independent clocks with shared reset sources and a synchronous counter per clock to demonstrate consumer behavior.
- tb/reset_bridge.mk - isolated Icarus build using cocotb, with no dependency on other RTL.
- tb/test_reset_bridge_rtl.py - self-checking cocotb tests. Start in explicit reset. Check POR and lock loss separately between edges, interrupted release, repeated resets, unequal clock periods, and one clock stopped through assertion and recovery. Check exact release edge, counter restart and independence. Sample after HDL updates, fail on unknowns after reset, and bound waits.

Tag every non-repo numeric choice with # ASSUMPTION: in the appropriate comment syntax, including simulated periods and offsets.
No YAML values are needed. If reading params/*.yaml use required keys, fail on missing or invalid data and demonstrate fallback_count == 0.
Do not claim metastability, timing or CDC/RDC signoff. Top-level wiring and constraints remain separate.

## Verification from repository root

~~~sh
python -m py_compile tb/test_reset_bridge_rtl.py
python -m unittest discover -s reference/tests
iverilog -g2012 -t null -s tb_reset_bridge rtl/reset_bridge.sv tb/tb_reset_bridge.sv
make -C tb -f reset_bridge.mk SIM=icarus
python tools/derive_check.py
~~~

Report tool versions, pass/fail counts, and any commands unavailable or skipped.
Keep known issues unchanged.
