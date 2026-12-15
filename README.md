# WMAS System Specification

Three layers, one source of truth each.

| Layer | Format | Location |
|---|---|---|
| Normative intent | AsciiDoc, RFC 2119 | `spec/` |
| Numbers | YAML / CSV (JSON is a generated export) | `params/` |
| Bit-exact behavior | Python reference model + golden vectors | `reference/` |

`archive/` holds the original v6.2.2 Word document the repository was imported from.
`eco/` holds engineering change orders; `eco/BACKLOG.adoc` lists gaps found while making the spec executable.
`tools/` holds the checks.
`AGENTS.md` is the instruction file for Claude, Gemini and other agents (`CLAUDE.md` and `GEMINI.md` point to it).

## Precedence

Prose wins on intent, params win on values, the reference model wins on bit-exact behavior where prose says conformance is to the model.
A disagreement between layers is a defect, resolved by an ECO.

## Rules

1. Prose is normative; tables and the reference model are referenced from it.
2. Numbers live in `params/`.
   Derived numbers are recomputed by `tools/derive_check.py` from `params/reconciliation.yaml`.
   Prose pulls values through generated attributes (`{p_total_iem_fast}`); `tools/numcheck.py prose` is a ratchet that stops new un-sourced literals.
3. The reference model is a conformance annex, not the spec.
4. JSON is generated (`make export`), never hand-edited, never committed.
5. A freeze is a signed annotated tag on a commit that contains `freeze/manifest-<tag>.json` (prose hash, parameter hash, vector hash, PDF SHA-256).

## Quick start

    pip install pyyaml
    make check

## Status of the import

The prose is a mechanical conversion of the Word file.
It is not yet in RFC 2119 language and many numbers are still literals in prose; the ratchet baseline records the current count.
Sub-specs B, C, D and E contain summary stubs that defer to earlier documents (see `eco/BACKLOG.adoc`, GAP-6).

## License

This project is dual-licensed - see the [LICENSE](./LICENSE) file for details.
