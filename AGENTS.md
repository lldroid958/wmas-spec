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
5. Run `make check`; it must pass with no new failures.
6. Open a PR.
   In the description list: what changed in each layer, which reconciliation checks moved, and anything you could not verify.

## Commands

- `make check`: reconciliation, prose-number ratchet, reference tests, every non-placeholder ECO.
- `make eco ECO=eco/<file>.adoc`: strict number check for one ECO (add `PROSE=1` to also require the numbers in prose).
- `make attrs`: regenerate `build/generated/params.adoc`.
- `make export`: JSON interchange export.
- `make pdf`: build the PDF (needs Docker).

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
2. **Required brief contents:** State the full public repo URL (`https://github.com/lldroid958/wmas-spec`), `main`-only dependencies (no unmerged branches or sibling tasks), read-only delivery rules, `# ASSUMPTION:` tagging for non-repo values, zero-fallback `params/*.yaml` loading, and exact verification commands.
3. **Sandbox for executable Qwen tasks:** Follow [the sandbox procedure](tools/qwen/README.md) before dispatch.
   Use the restricted Qwen launcher and allow only task-specific new draft paths.
   Qwen may write and read drafts and run Python and Icarus directly in offline scratch against pinned public main.
   Include the full commit SHA and require observed test results and explicit skips in the final delivery.
   Require Qwen to correct failures and retest its final drafts. Independently review and verify the returned files.
   Stop if isolation is unavailable. Never run unreviewed submissions on the host.
4. **Checking in returned deliverables:** Never trust unverified external outputs—write files locally, run `py_compile`, `python -m unittest`, CLI smoke runs, and `python tools/derive_check.py` (or `make check`), fix any defects found, branch from `origin/main`, open a PR listing layer impact and observed results, and update `handoff/README.md` (`PR OPEN` / `MERGED`).

## Style

AsciiDoc, one sentence per line, sentences short enough to diff.
Do not reflow existing paragraphs unless the task is an ECO-0000-style normative-language pass.
State uncertainty plainly; say what you checked and what you did not.
