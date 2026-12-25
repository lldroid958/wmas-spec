# Qwen local authoring

Qwen can write, test and debug new Python and SystemVerilog drafts directly.
The Windows client talks to a local stdio MCP server.
The client uses the Qwen subscription for model requests.
Only the disposable Linux test containers execute draft code.
No model tool has access to the host shell, checkout, Docker socket or credentials.

## One-time setup and checks

Use Windows Qwen Code 0.31.0 in its default per-user installation, Python 3.12 or newer and a trusted local Docker engine running Linux containers.
Use a local Docker context with DOCKER_HOST unset.
Run from this worktree in PowerShell.
Build using only the reviewed Dockerfile as input.
Package installation and image build need network access.

```powershell
git fetch origin main
python -m venv "$env:LOCALAPPDATA\wmas-qwen-env"
$py = "$env:LOCALAPPDATA\wmas-qwen-env\Scripts\python.exe"
& $py -m pip install -r tools/qwen/requirements.txt
Get-Content -Raw tools/qwen/Dockerfile | docker build -t wmas-qwen-test:1 -
$env:WMAS_TEST_DOCKER = '1'
& $py -m unittest tools.qwen.test_run tools.qwen.test_author tools.qwen.test_client -v
```

Require all checks to pass on the execution host before dispatch.
The client probe uses the installed Qwen CLI with a temporary profile, dummy credentials, localhost model responses and a mock execution result.
It checks the tool names exposed to the model and exercises all three calls.
The live tests separately exercise actual MCP, Python, Icarus, draft correction, scratch disposal and mount protection.
If the client version, tool surface, isolation or dependencies fail verification, stop and report the blocker.
Never fall back to executing unreviewed drafts on Windows.
Do not substitute plan mode or a generic Qwen shell session.

## Dispatch one approved task

Follow the main-worktree tracker and backlog procedure in AGENTS.md.
Record the full public main SHA in the brief at creation and use that same SHA for dispatch.
Include only public task inputs and the approved new paths.
Supply exact task-specific verification commands.
Use a separate launcher process per handoff.
The following example assumes the task has been approved and the shell variables point to the intended local brief and recorded SHA.

```powershell
& $py -I tools/qwen/launch.py --pin $pin --brief $brief --allow tb/tb_example.sv --allow tb/test_example.py
```

The launcher uses bare mode, an explicit tool exclusion list and one trusted MCP server.
It passes the brief through stdin and does not change global Qwen settings.
Trust applies only to the three server tools.
Use the following brief text alongside the existing required fields.

> Use write_draft(path, source) to create or replace each approved file with complete source.
> Use read_draft(path) to inspect the exact stored draft.
> Use run_test(script) to inspect public inputs and run Python and Icarus checks directly.
> Each script runs under Bash with errexit, nounset and pipefail.
> Compile and run a simulation in one call.
> Only write_draft edits persist between calls.
> Read the exit code and diagnostics, fix failures and rerun all checks on the final drafts.
> Return complete final files in path-labelled blocks with SHA-256s, commands, actual outcomes, PASS markers, skips and unverified items.
> Do not edit the repository, request credentials, commit or publish.

Example scripts for run_test follow.

```bash
python -m py_compile tb/test_example.py
python -m unittest discover -s tb -p test_example.py -v
iverilog -g2012 -s tb_example -o /tmp/test.vvp rtl/cdc_level.sv tb/tb_example.sv
vvp /tmp/test.vvp
python tools/derive_check.py
```

## Isolation and check-in

The server accepts up to 16 explicitly approved new files directly under tb or tools with .py or .sv extensions, each up to 1 MiB.
It keeps these drafts in a private temporary directory for this session.
Draft files disappear at normal session exit, so retain the returned text and evidence.
Each test sees read-only mounts of the pinned Git export and draft sources, copied to fresh writable scratch.
Git metadata, handoff records and untracked files are excluded.
The container runs as a non-root user with a read-only root, no external networking, no capabilities, one CPU, 512 MiB memory, 64 processes, 256 MiB work space and 64 MiB temporary space.
Limits are 16000 script bytes, 180 seconds per command, a 200-second host watchdog and 1 MiB combined output.
No host output directory is writable by test scripts.

Treat all outputs as untrusted.
Review the returned source, compare its UTF-8 bytes with the reported hashes and independently replay the required targeted checks.
For example, save reviewed drafts outside the checkout and run the broker from the repository root.

```powershell
& $py tools/qwen/run.py --pin $pin --file tb/tb_example.sv ../draft/tb_example.sv --file tb/test_example.py ../draft/test_example.py -- python -m unittest discover -s tb -p test_example.py -v
```

Reject missing tests, skips, timeouts and missing expected markers even on exit zero.
Follow the existing quick gate, feature PR and local tracker requirements.
GitHub Actions owns the full matrix.
