# WMAS verification toolchain

## 1. Local verification before PR

Use Windows CPython 3.14.4, NumPy 2.5.5 and PyYAML 6.0.5 for the quick gate.
These pins match the Windows authoring environment at adoption.
Check `git config --show-origin --get-all core.hooksPath` and inspect the active hooks directory and linked worktrees.
Preserve existing hooks before enabling `git config --local core.hooksPath .githooks`.
This configuration is shared across worktrees and resolves relative to each checkout.
A checkout without the hook must run the commands explicitly.

Before feature pushes and PRs run both commands from the repository root.

```powershell
python tools/check_params.py
python tools/verify.py check --level quick
```

The first command delegates to the canonical parameter reconciliation.
Quick runs registry preflight and unit tests only.
For returned external work, retain independent targeted compilation, unit and CLI smoke checks on reviewed files.
Record failures, omissions and reasons.
Never run a full local matrix as a commit or push gate.
GitHub Actions owns full verification.

## 2. FPGA verification contract

Before RTL edits run `python tools/verify.py list`.
Find every owner and related shard for the affected inputs in the [ledger](verification-ledger.md).
Read the harnesses, assertions, assumptions, parameters, covers and ledger entries.
Review shared inputs even when direct file overlap does not identify them.
Preserve existing coverage.
Debug a specific registered Icarus target with `python tools/verify.py check rtl:adpcm` or substitute its actual shard.
Use a specific formal job when one exists.
Shared tooling edits need no local Verilator bridge.
WMAS currently has no formal tasks or Verilator targets.
Introduce any future proof with its registry entry, explicit proof inputs, CI job, replay command and reviewed coverage ledger in the same PR.

## 3. Targeted Verilator authoring

Use only GCP instance `cocotb-with-verilator` in `us-central1-f`.
Use `python tools/gcp_verify.py rtl:<shard>` for one registered Verilator shard at a clean committed revision.
Verify that the VM is available for exclusive use and has a clean matching WMAS checkout at `~/wmas-spec`.
The helper checks the remote revision and does not push, fetch or replace remote files.
Set the two-hour shutdown timer immediately after startup and stop the VM in a finally block even on failure.
Investigate any stop failure immediately.
Never sweep the VM.
A manual affected replay requires a known base, RTL/testbench-only changes, no SHARED_DEPS and verification that selection contains only the intended Verilator targets.
Shared inputs include toolchain files, common helpers, registry, parameters and reference data.
If selection cannot be verified, use one explicit shard.
No affected replay is eligible with the current registry.

Use this fallback only when the helper is unavailable or bypassed.
Supply the approved Verilator shard in `$Shard` and verify its registry entry before starting.
Use the WMAS checkout only.

```powershell
if ($Shard -notmatch '^rtl:[a-z0-9_]+$') { throw 'One shard required' }
$owners = python tools/verify.py list
if ($LASTEXITCODE -or !($owners -match "^$Shard verilator ")) { throw 'Unregistered Verilator target' }
$revision = git rev-parse HEAD
if ($LASTEXITCODE -or $revision -notmatch '^[0-9a-f]{40}$') { throw 'Unknown HEAD' }
$dirty = git status --porcelain
if ($LASTEXITCODE -or $dirty) { throw 'Clean committed revision required' }
$vm = 'cocotb-with-verilator'
$zone = '--zone=us-central1-f'
gcloud compute instances start $vm $zone
if ($LASTEXITCODE) { throw 'Start failed' }
try {
    gcloud compute ssh $vm $zone --command="sudo shutdown -h +120"
    if ($LASTEXITCODE) { throw 'Timer failed' }
    $cmd = 'source ~/cocotb-env/bin/activate && cd ~/wmas-spec && test "$(git rev-parse HEAD)" = {0} && test -z "$(git status --porcelain)" && python tools/verify.py check {1}' -f $revision,$Shard
    gcloud compute ssh $vm $zone --command=$cmd
    if ($LASTEXITCODE) { throw 'Replay failed' }
} finally {
    gcloud compute instances stop $vm $zone
    if ($LASTEXITCODE) { throw 'VM stop failed. Investigate immediately.' }
}
```

## 4. Push and evidence

Open a feature or draft PR.
Include exact commands, revision, seed or deterministic status, actual outcomes, omitted tests and reasons.
Explain every assumption, parameter, depth, timeout, engine and abstraction change with source, evidence and coverage implications.
Never suppress undriven signals with setundef, weaken assertions, add unjustified assumptions, silently reduce parameters or raise timeouts as a first response.
State the bounds and abstractions of each result.
UNKNOWN, TIMEOUT, ERROR and SKIPPED establish no proof.
Require a ledger diff and reviewer sign-off for proof input changes.
Only humans merge after green checks and proof-input review.

## 5. CI monitoring and review

Run `powershell -NoProfile -File tools/watch-ci.ps1 -Pr 123` using the actual PR number.
Let this single script poll immediately, every 60 seconds through minute three and every 180 seconds thereafter.
Use the longest practical tool wait.
The default timeout is 120 minutes.
Leave verbose logs under `build/`.
Avoid redundant updates and return to investigation only on completion, actionable change, failure or timeout.
After exit inspect the reported checks and log for the exact PR revision.
Compare all simulation and formal jobs with the ledger.
Inspect each task, trace, skipped target and performance warning in the Actions logs and artifacts.
Investigate missing jobs or unexpected skips even after a successful watcher exit.
Record findings and omitted checks in the PR and re-watch any changed head.
