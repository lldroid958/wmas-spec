# WMAS verification

## Windows authoring

Run `python tools/verify.py check --level quick` before a feature push or PR.
It checks the registry, reconciles parameters and runs focused unit tests.
Use the installed Python environment with PyYAML and the dependencies for your task.
No simulator, cloud access or exact package patch versions are required for quick checks.
Check existing hooks before enabling the same gate with `git config --local core.hooksPath .githooks`.
Git shares this setting across worktrees.

For RTL changes, use `python tools/verify.py list` to find relevant owners and related tests.
Run just the target under development, for example `python tools/verify.py check rtl:fifo_min`.
Preserve coverage and keep the [registry](verification-ledger.md) current when adding or changing targets.
Do not run the full suite or matrix before a commit or push.

## Optional GCP authoring

Use `cocotb-with-verilator` in `us-central1-f` only to debug a Verilator target that needs the missing Windows bridge.
Shared tooling changes need no VM.
WMAS currently has no Verilator shards, so the helper rejects all current targets before starting the VM.

For a registered Verilator target, use `python tools/gcp_verify.py rtl:<target>` from a clean committed checkout.
The VM needs the same clean revision at `~/wmas-spec`.
Set `$env:TESTCASE` to a single test name for a specific replay and clear it afterwards.
The helper starts the VM, immediately schedules `sudo shutdown -h +120`, runs the target and stops the VM in a finally block.
If running manually, follow the same sequence even on failure.
Keep sim_build/ and ccache warm.

Never sweep the VM.
For a manual `python tools/verify.py check --changed` replay, set WMAS_BASE to a known ancestor SHA and WMAS_EXPECT to the reviewed space-separated Verilator targets.
Only committed RTL or testbench changes with no shared dependencies qualify.

## Push and review

If an older hook fails solely because cocotbvpi_verilator is missing, run quick independently.
After it passes, `git push --no-verify` is allowed for that feature or draft branch only.
Disclose the bypass and any failed or omitted checks.

Open a feature or draft PR.
Actions owns the full matrix and reuses matching `.ci-cache/` success stamps.
Use `powershell -NoProfile -File tools/watch-ci.ps1 -Pr 123` with the actual PR number.
Let the script poll every minute for three minutes and every three minutes thereafter, logging under build/.
Inspect the reported results and unexpected skips when it exits.
Use `gh run watch <run-id>` or `gh run view <run-id> --log-failed` for focused investigation.

Report relevant commands and outcomes, including revision and seed for simulation replays.
For proof input changes, record the rationale and coverage impact in the ledger and obtain reviewer sign-off.
Preserve assertions and justify assumptions, parameters, engines, bounds, abstractions and timeouts.
Never hide undriven signals with setundef or raise timeouts as a first response.
Bounded or abstract results apply only within their stated limits.
UNKNOWN, TIMEOUT, ERROR and SKIPPED establish no proof.
Only humans merge after review and green required checks.
