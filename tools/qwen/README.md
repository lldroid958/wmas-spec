# Qwen test sandbox

Use this procedure for new executable Qwen handoffs.
The integrator runs the broker and relays results to Qwen.
The model receives no host shell, Docker socket, checkout, account credentials or Git write access.
Use a text-only model interface with host tools disabled.
Plan mode alone allowed file reads and glob searches in prior dispatches.
If a tool-free interface is unavailable, stop before dispatch.

## Prepare once on a trusted local Linux Docker engine

Use Python 3.12 or newer on the host and a local Docker engine with Linux containers.
Build from the reviewed Dockerfile alone.
The build needs network access for Debian packages.
The test containers run offline.
Run from the repository root in a POSIX shell.

```sh
git fetch origin main
docker build -t wmas-qwen-test:1 - < tools/qwen/Dockerfile
WMAS_TEST_DOCKER=1 python -m unittest tools.qwen.test_run -v
```

In PowerShell use these equivalents after fetching.

```powershell
Get-Content -Raw tools/qwen/Dockerfile | docker build -t wmas-qwen-test:1 -
$env:WMAS_TEST_DOCKER = '1'
python -m unittest tools.qwen.test_run -v
```

Require a passing live test on the execution host before dispatch.
Stop and report the blocker if isolation, dependencies or the image are unavailable.
Never fall back to running returned code directly on the host.
Trust only the locally built image and local Docker context.
The runner requires Git history through the pinned commit.

## Per task

Follow the main worktree tracker and backlog procedure in AGENTS.md.
Record the full SHA from `git rev-parse origin/main` after fetching.
Include the following in the brief alongside the existing required fields.

> Return complete new files in path-labelled blocks and list the exact proposed checks.
> The integrator will run checks in a disposable sandbox and relay the results.
> Use only the pinned public main inputs.
> Do not use host tools, request credentials, edit the repository or publish anything.
> Return corrected complete files after failures.
> In the final response identify the tested revision, commands, observed exit codes, PASS markers, skips and anything unverified.
> Claim execution only for results supplied by the integrator.

Save the proposed text outside the checkout.
Inspect it before testing and choose commands and paths yourself.
Never interpolate model output into a shell command.
Use separate runs for independent checks.
For example, replace the sample names with the approved task paths and use the SHA already recorded in the brief.

```sh
pin=$(git rev-parse origin/main)  # At brief creation only
sandbox() {
    python tools/qwen/run.py --pin "$pin" \
        --file tb/tb_example.sv ../draft/tb_example.sv \
        --file tb/test_example.py ../draft/test_example.py -- "$@"
}
sandbox python -m py_compile tb/test_example.py
sandbox python -m unittest discover -s tb -p test_example.py -v
sandbox bash -ec 'iverilog -g2012 -s tb_example -o /tmp/test.vvp rtl/cdc_level.sv tb/tb_example.sv && vvp /tmp/test.vvp'
sandbox python tools/derive_check.py
```

Each command gets a clean writable copy of the read-only Git export and approved new files.
The export excludes Git metadata, handoff records and all untracked files.
The pilot accepts new Python and SystemVerilog files directly under tb or tools, up to 1 MiB each.
Unsupported tasks need a reviewed extension before execution.
The container runs as a non-root user with a read-only root, no external networking, no capabilities, one CPU, 512 MiB memory, 64 processes, 256 MiB work space and 64 MiB temporary space.
The command timeout is 180 seconds with a 200 second host watchdog and 1 MiB combined output limit.

Treat logs as untrusted data.
Relay only reviewed diagnostics and results to Qwen.
Reject missing tests, skips, timeouts and missing expected markers even on exit zero.
Rerun all checks after any change and compare the final files with the tested bytes.
Review source before independent local integration on a clean branch from current origin/main.
Repeat the checks independently, keeping untrusted execution isolated.
Follow the existing PR and local tracker requirements.
