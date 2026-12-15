#!/usr/bin/env python3
"""Number lint.

  numcheck.py eco <eco.adoc> [--prose]   strict: every number in an ECO must exist in params/
  numcheck.py prose [--update]           ratchet: count of prose numbers not in params may only fall

An ECO carries a machine-readable change list in its first `////` comment block:

    ////
    changes:
      - {param: total_iem_fast, old: 2.16, new: 2.10}
    ////

`new` must equal the committed parameter value (ECO and params land in the same commit).
`old` values are allowed to appear in the ECO text.  Append `// numcheck:ignore` to a line to skip it.
Exponent expressions (2^24) and identifiers (D1, RK-8, v6.3, ECO-0001, section refs) are not numbers here.
"""
from __future__ import annotations
import glob, json, os, re, sys
import yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import ROOT, load_params, numeric_leaves

STRIP = [
    (re.compile(r"^.*//\s*numcheck:ignore.*$", re.M), ""),
    (re.compile(r"\b\d{4}-\d{2}-\d{2}\b"), " "),                    # dates
    (re.compile(r"§\s*[\d.]+(?:[–-]\d+)?"), " "),                   # section refs
    (re.compile(r"\S*\^\S*"), " "),                                 # 2^24, 10^-7, n^2
    (re.compile(r"\b[A-Za-z_]+[-_]?\d[\w.\-]*"), " "),              # D1, RK-8, M1-COD-1, v6.2.2-A, e_b9
    (re.compile(r"\b\d+(?:\.\d+){2,}\b"), " "),                     # 6.2.2
    (re.compile(r"^\s*\d+\.\s", re.M), " "),                        # numbered list markers
    (re.compile(r"^=+\s*[\d.]+\s", re.M), " "),                     # numbered headings
    (re.compile(r"https?://\S+"), " "),
]
NUM = re.compile(r"(?<![\w.])(\d[\d,]*(?:\.\d+)?)(?![\w])")


def strip_comment_blocks(text: str) -> str:
    return re.sub(r"^////\n.*?^////\n", "", text, flags=re.M | re.S)


def numbers(text: str) -> list[float]:
    text = strip_comment_blocks(text)
    for rx, rep in STRIP:
        text = rx.sub(rep, text)
    out = []
    for m in NUM.finditer(text):
        try:
            out.append(float(m.group(1).replace(",", "")))
        except ValueError:
            pass
    return out


def known(v: float, pool: set[float]) -> bool:
    return any(abs(abs(v) - abs(p)) <= 1e-9 * max(1.0, abs(v)) for p in pool)


def read_changes(text: str) -> list[dict]:
    m = re.search(r"^////\n(.*?)^////\n", text, flags=re.M | re.S)
    if not m:
        return []
    doc = yaml.safe_load(m.group(1)) or {}
    return doc.get("changes", [])


def eco_chain_history() -> tuple[dict[str, str], set[float]]:
    """Return (last_eco_path_per_param, historical_eco_values) across all active ECOs."""
    last_touch: dict[str, str] = {}
    hist_vals: set[float] = set()
    eco_dir = os.path.join(ROOT, "eco")
    for p in sorted(glob.glob(os.path.join(eco_dir, "*.adoc"))):
        base_name = os.path.basename(p)
        if base_name in ("TEMPLATE.adoc", "BACKLOG.adoc"):
            continue
        t = open(p, encoding="utf-8").read()
        if re.search(r"^:status:\s*placeholder\s*$", t, flags=re.M):
            continue
        norm = os.path.normpath(os.path.abspath(p))
        for ch in read_changes(t):
            last_touch[ch["param"]] = norm
            for key in ("new", "old"):
                val = ch.get(key)
                if isinstance(val, (int, float)):
                    hist_vals.add(float(val))
                elif isinstance(val, list):
                    for item in val:
                        if isinstance(item, (int, float)):
                            hist_vals.add(float(item))
    return last_touch, hist_vals


def cmd_eco(path: str, with_prose: bool) -> int:
    text = open(path, encoding="utf-8").read()
    if re.search(r"^:status:\s*placeholder\s*$", text, flags=re.M):
        print(f"skipped (placeholder): {path}")
        return 0
    params = load_params()
    pool = numeric_leaves()
    last_touch, hist_vals = eco_chain_history()
    norm_self = os.path.normpath(os.path.abspath(path))
    bad = 0
    allowed_old: set[float] = set()
    for ch in read_changes(text):
        name = ch["param"]
        is_latest = last_touch.get(name) == norm_self
        if ch.get("removed"):
            if is_latest and name in params:
                print(f"FAIL  {name}: ECO removes parameter but params still defines it")
                bad += 1
            if "old" in ch and isinstance(ch["old"], (int, float)):
                allowed_old.add(float(ch["old"]))
            continue
        if not is_latest:
            if isinstance(ch.get("new"), (int, float)):
                allowed_old.add(float(ch["new"]))
            if isinstance(ch.get("old"), (int, float)):
                allowed_old.add(float(ch["old"]))
            continue
        if name not in params:
            print(f"FAIL  change targets unknown parameter '{name}'")
            bad += 1
            continue
        cur = params[name]["value"]
        if isinstance(cur, list) or isinstance(ch["new"], list):
            if cur != ch["new"]:
                print(f"FAIL  {name}: ECO says new={ch['new']} but params has {cur}")
                bad += 1
        elif float(cur) != float(ch["new"]):
            print(f"FAIL  {name}: ECO says new={ch['new']} but params has {cur}")
            bad += 1
        if "old" in ch and isinstance(ch["old"], (int, float)):
            allowed_old.add(float(ch["old"]))
    prose_pool: set[float] = set()
    if with_prose:
        for p in glob.glob(os.path.join(ROOT, "spec", "**", "*.adoc"), recursive=True):
            prose_pool.update(numbers(open(p, encoding="utf-8").read()))
    for v in sorted(set(numbers(text))):
        if not known(v, pool | allowed_old | hist_vals):
            print(f"FAIL  number {v:g} appears in the ECO but in no params/ table")
            bad += 1
        elif with_prose and not known(v, prose_pool | allowed_old):
            print(f"WARN  number {v:g} is in params/ but absent from spec prose")
    print("ECO numbers OK" if not bad else f"{bad} problem(s)")
    return 1 if bad else 0


def prose_unsourced() -> dict:
    pool = numeric_leaves()
    per_file = {}
    for p in sorted(glob.glob(os.path.join(ROOT, "spec", "sections", "*.adoc"))):
        nums = numbers(open(p, encoding="utf-8").read())
        per_file[os.path.relpath(p, ROOT)] = sum(1 for v in nums if not known(v, pool))
    return per_file


def cmd_prose(update: bool) -> int:
    cur = prose_unsourced()
    base_path = os.path.join(ROOT, "tools", "prose_baseline.json")
    total = sum(cur.values())
    if update or not os.path.exists(base_path):
        json.dump(cur, open(base_path, "w"), indent=1, sort_keys=True)
        print(f"baseline written: {total} un-sourced numeric literals in prose")
        return 0
    base = json.load(open(base_path))
    worse = {k: (base.get(k, 0), v) for k, v in cur.items() if v > base.get(k, 0)}
    for k, (b, v) in worse.items():
        print(f"FAIL  {k}: {v} un-sourced numeric literals (baseline {b})")
    print(f"prose literals not in params/: {total} (baseline {sum(base.values())})")
    return 1 if worse else 0


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["eco"] and len(a) >= 2:
        sys.exit(cmd_eco(a[1], "--prose" in a))
    if a[:1] == ["prose"]:
        sys.exit(cmd_prose("--update" in a))
    print(__doc__)
    sys.exit(2)
