# Agent instructions (Claude, Gemini, any other coding agent)

This repository is the WMAS system specification.
Humans own decisions and merges.
Agents draft ECOs, find inconsistencies, and keep the three layers in sync.

## The three layers and who wins

| Layer | Where | Owns |
|---|---|---|
| Prose (normative) | `spec/` AsciiDoc, RFC 2119 keywords | intent, requirements, rationale, rejected options, freeze scope |
| Parameters | `params/*.yaml`, `params/*.csv` | every number; derived numbers are asserted in `params/reconciliation.yaml` |
| Behavior | `reference/` (Python) + `reference/vectors/` | bit-exact behavior, only where prose says conformance is to the model |

Prose wins on intent.
Params win on values.
The reference model wins on bit-exact behavior where the prose says so.
If layers disagree, that is a defect: report it and propose an ECO.
Never resolve it silently by editing the layer that is easiest to change.

## Hard rules

1. Never edit generated files: `build/**`, `reference/vectors/*.json` (regenerate with `reference/gen_vectors.py`), anything JSON.
2. Never edit `freeze/`, create tags, or rewrite history.
3. A parameter change SHALL ship in the same commit as an ECO whose `changes:` block lists it (see `eco/TEMPLATE.adoc`).
4. New normative sentences use SHALL / SHALL NOT / SHOULD / MAY, one sentence per line, and no literal numbers that exist in `params/`; use `{p_<param_name>}`.
5. Do not change `reference/` or its vectors to make a test pass.
   A change there needs an ECO and a new vector hash.
6. Anything in the model that the spec does not state is marked `ASSUMPTION` in code and listed in `eco/BACKLOG.adoc`.
7. Known issues (`known_issue:` in `params/reconciliation.yaml`) are reported, not "fixed", unless the task is the ECO that fixes them.

## Writing an ECO

1. Branch `eco/<id>` from `main`.
2. Copy `eco/TEMPLATE.adoc` to `eco/<id>-<slug>.adoc`; fill Intent, Rationale, Rejected options, Freeze scope.
3. Make the prose, params, reconciliation and (if needed) reference changes the ECO describes.
4. Add one `changes:` entry per parameter touched (`param`, `old`, `new`).
5. Run the quick gate and targeted authoring checks below. GitHub Actions runs full verification.
6. Open a PR.
   In the description list: what changed in each layer, which reconciliation checks moved, and anything you could not verify.

## Commands

- `make check`: reconciliation, prose-number ratchet, reference tests, every non-placeholder ECO.
- `make eco ECO=eco/<file>.adoc`: strict number check for one ECO (add `PROSE=1` to also require the numbers in prose).
- `make attrs`: regenerate `build/generated/params.adoc`.
- `make export`: JSON interchange export.
- `make pdf`: build the PDF (needs Docker).

## FPGA verification contract

Read [the verification toolchain](docs/18-verification-toolchain.md) before work.
Before RTL edits run `python tools/verify.py list` and review owners, related shards, assertions, assumptions, parameters, covers and ledger entries.
Preserve coverage and require ledger diffs and reviewer sign-off on proof inputs.
Use the pinned Windows environment and inspect hooks before setting `git config --local core.hooksPath .githooks`.
Before feature pushes and PRs run `python tools/check_params.py` and `python tools/verify.py check --level quick`.
Quick runs unit tests and preflight only.
Run relevant targeted authoring checks and disclose failures and unrun tests.
Never run the full matrix locally before committing or pushing.
Shared tooling edits need no Verilator bridge and must not trigger a VM sweep or block feature pushes for a missing bridge.
Use the narrow missing-bridge exception in section 4 only for feature or draft pushes.
Use only a targeted formal or Icarus replay for debugging and only the documented GCP procedure for targeted Verilator authoring.
GitHub Actions owns full verification on feature or draft PRs and manages .ci-cache/ success stamps for the full matrix.
Follow sections 4 and 5 for evidence and review before human merge.

## Token-efficient CI monitoring

Run `powershell -NoProfile -File tools/watch-ci.ps1 -Pr 123` with the actual PR number.
Use the longest practical tool wait and let the single script own polling and logging under `build/`.
Poll every 60 seconds for the first three minutes and every 180 seconds thereafter.
Return control only on failure, completion, timeout or an actionable change.
Avoid redundant updates and resume investigation automatically after exit per section 5.

## Handoff & Check-In Policy

`handoff/README.md` is the single repo-wide tracker for external agent (e.g., Qwen) handoffs.

**Local handoff records:** Use `git worktree list --porcelain` to locate the worktree on `refs/heads/main`.
Read and update `handoff/README.md` there before dispatch and at every status change, even when working on another branch.
Keep linked briefs beside the tracker in that worktree and verify each entry and link before dispatch.
Leave tracker edits unstaged and new briefs untracked. Never commit, push, or include handoff records in a PR unless the user explicitly requests publication.
Preserve local entries across updates and check the staged diff before committing other work.
If no local main worktree is available, report the blocker before dispatch.
Implementation branches and PRs still follow the check-in rules below.

1. **Before handing off:** Check `handoff/README.md` and `eco/BACKLOG.adoc` to avoid duplicating active/merged tasks; create `handoff/qwen-task-<N>-<slug>.md` and add it to `handoff/README.md` as `HANDOFF READY`.
2. **Required brief contents:** State the full public repo URL (`https://github.com/lldroid958/wmas-spec`), `main`-only dependencies (no unmerged branches or sibling tasks), assigned paths, `# ASSUMPTION:` tagging for non-repo values, zero-fallback `params/*.yaml` loading, and exact verification commands.
3. **Local Qwen authoring:** Give each task a fresh detached worktree at the recorded main commit.
   Qwen may edit its assigned files, run native Python, Icarus and other relevant local tools, and fix failures there.
   Qwen must leave changes uncommitted and report changed paths, commands, outcomes and omissions.
   No staging, commits, pushes, PRs, merges or changes to other worktrees by Qwen.
4. **Integrator check-in:** Inspect tracked and untracked files, review the diff and independently rerun relevant checks on the approved changes on a feature branch from `origin/main`.
   Run the quick gate and disclose failures or omissions in the PR with layer impact.
   Update the local tracker at each status change and remove the task worktree only after preserving all needed work.

### Native Windows handoff

Use a trusted local session.
A detached worktree separates edits but shares Git metadata and Windows account permissions.
No container or custom tool server is required.
Use the installed tools on the session PATH.
For OSS CAD Suite, prepend both its bin and lib directories when Icarus is needed.

Run the following from the main worktree after preparing the brief.
Set `$brief` to its path and `$pin` to the full SHA recorded from the fetched `origin/main`.

```powershell
$task = Join-Path $env:TEMP ("wmas-qwen-" + [guid]::NewGuid())
$instructions = Get-Content -Raw -LiteralPath $brief -ErrorAction Stop
git worktree add --detach $task $pin
if ($LASTEXITCODE) { throw 'Worktree creation failed' }
Push-Location -LiteralPath $task -ErrorAction Stop
try {
    $instructions | qwen --approval-mode auto -p "Follow the supplied brief and leave edits uncommitted."
    if ($LASTEXITCODE) { Write-Warning "Review incomplete Qwen run in $task" }
    git status --short --untracked-files=all
    git diff
} finally {
    Pop-Location
}
```

For interactive work use `qwen --approval-mode auto-edit` inside the task worktree, supply the brief in the session and review shell requests.
Inspect new files separately because `git diff` omits untracked files.
Keep the brief and tracker outside the task worktree.

## Style

AsciiDoc, one sentence per line, sentences short enough to diff.
Do not reflow existing paragraphs unless the task is an ECO-0000-style normative-language pass.
State uncertainty plainly; say what you checked and what you did not.
