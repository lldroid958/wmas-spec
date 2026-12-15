#!/usr/bin/env python3
"""Freeze manifest: prose hash + parameter hash + vector hash (+ PDF SHA-256).

  freeze.py create <tag> [--pdf build/wmas-spec.pdf]   write freeze/manifest-<tag>.json, print the tag command
  freeze.py verify <manifest.json> [--pdf ...]          recompute from the working tree and compare

Hashes are over (relative path, sha256(content with CRLF->LF)) pairs, sorted by path.
The manifest is committed in the freeze commit; the annotated, signed tag points at that commit.
The PDF cannot be hashed inside the commit that builds it, so its digest lives in the manifest
(added at freeze time from the pinned-toolchain build) and in the tag message.
"""
from __future__ import annotations
import glob, hashlib, json, os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import ROOT

GROUPS = {
    "prose": ["spec/**/*.adoc"],
    "params": ["params/*.yaml", "params/*.csv"],
    "vectors": ["reference/vectors/**/*", "reference/wmas_ref/**/*.py", "reference/gen_vectors.py"],
}


def digest_files(patterns) -> str:
    paths = sorted({p for pat in patterns for p in glob.glob(os.path.join(ROOT, pat), recursive=True)
                    if os.path.isfile(p) and "__pycache__" not in p})
    h = hashlib.sha256()
    for p in paths:
        data = open(p, "rb").read().replace(b"\r\n", b"\n")
        h.update(os.path.relpath(p, ROOT).encode() + b"\0" + hashlib.sha256(data).digest())
    return h.hexdigest()


def pdf_sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest() if path else None


def main():
    a = sys.argv[1:]
    pdf = a[a.index("--pdf") + 1] if "--pdf" in a else None
    if a[:1] == ["create"] and len(a) >= 2:
        tag = a[1]
        if subprocess.run(["git", "-C", ROOT, "status", "--porcelain"], capture_output=True, text=True).stdout.strip():
            sys.exit("working tree not clean: commit first")
        m = {"tag": tag, **{k: digest_files(v) for k, v in GROUPS.items()}, "pdf_sha256": pdf_sha(pdf)}
        os.makedirs(os.path.join(ROOT, "freeze"), exist_ok=True)
        path = os.path.join(ROOT, "freeze", f"manifest-{tag}.json")
        json.dump(m, open(path, "w"), indent=1, sort_keys=True)
        print(f"wrote {path}\nnext:\n  git add freeze && git commit -m 'freeze {tag}'\n"
              f"  git tag -s {tag} -m \"{tag} prose={m['prose'][:12]} params={m['params'][:12]} "
              f"vectors={m['vectors'][:12]} pdf={(m['pdf_sha256'] or 'none')[:12]}\"")
        return 0
    if a[:1] == ["verify"] and len(a) >= 2:
        m = json.load(open(a[1]))
        bad = [k for k, v in GROUPS.items() if digest_files(v) != m[k]]
        if m.get("pdf_sha256") and pdf and pdf_sha(pdf) != m["pdf_sha256"]:
            bad.append("pdf")
        print("freeze verified" if not bad else f"MISMATCH: {', '.join(bad)}")
        return 1 if bad else 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
