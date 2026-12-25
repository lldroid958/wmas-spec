"""Replay exactly one committed Verilator shard on the dedicated authoring VM."""
import argparse
import os
import re
import subprocess
from verify import ROOT, registry

VM = "cocotb-with-verilator"
ZONE = "--zone=us-central1-f"


def ssh(command):
    subprocess.run(["gcloud", "compute", "ssh", VM, ZONE, "--command=" + command], check=True, cwd=ROOT)


def replay(shard, revision, testcase=""):
    if not re.fullmatch(r"rtl:[a-z0-9_]+", shard) or not re.fullmatch("[0-9a-f]{40}", revision):
        raise ValueError("Expected one registered shard and a full SHA")
    if testcase and not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", testcase):
        raise ValueError("Expected one test function name")
    prefix = f"TESTCASE={testcase} " if testcase else ""
    power("start")
    try:
        ssh("sudo shutdown -h +120")
        command = ("source ~/cocotb-env/bin/activate && cd ~/wmas-spec && "
                   f'test "$(git rev-parse HEAD)" = {revision} && '
                   'test -z "$(git status --porcelain)" && '
                   f"{prefix}python tools/verify.py check {shard}")
        ssh(command)
    finally:
        power("stop")


def power(action):
    subprocess.run(["gcloud", "compute", "instances", action, VM, ZONE, "--quiet"],
                   cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("shard")
    shard = parser.parse_args().shard
    rows = registry()
    if shard not in rows or rows[shard][0] != "verilator":
        parser.error("Expected a registered Verilator shard. VM left off.")
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT):
        parser.error("Commit work in a clean worktree first")
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    replay(shard, revision, os.environ.get("TESTCASE", ""))


if __name__ == "__main__":
    main()
