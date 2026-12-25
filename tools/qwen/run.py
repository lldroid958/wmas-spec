"""Broker one test command against a pinned public main snapshot in local Docker."""
import argparse
import io
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import uuid

ROOT = Path(__file__).resolve().parents[2]
IMAGE = "wmas-qwen-test:1"
LIMIT = 1024 * 1024


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def stage(pin, files, base):
    if not re.fullmatch("[0-9a-f]{40}", pin):
        raise ValueError("expected full main commit SHA")
    git("merge-base", "--is-ancestor", pin, "refs/remotes/origin/main")
    snapshot, draft = base / "snapshot", base / "draft"
    snapshot.mkdir()
    draft.mkdir()
    # Never mount the checkout, Git metadata, tracker, or untracked files.
    archive = git("archive", "--format=tar", pin, "--", ".", ":(exclude)handoff")
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        for item in tar:
            if not (item.isfile() or item.isdir()):
                raise ValueError("unsupported archive entry " + item.name)
            tar.extract(item, snapshot, filter="data")
    for dest, source in files:
        if not re.fullmatch(r"(tb|tools)/[A-Za-z0-9_]+\.(sv|py)", dest):
            raise ValueError("expected tb/ or tools/ draft source file")
        target = draft / dest
        if (snapshot / dest).exists() or target.exists():
            raise ValueError("only new files allowed: " + dest)
        src = Path(source)
        if src.is_symlink() or not src.is_file() or src.stat().st_size > LIMIT:
            raise ValueError("expected regular draft file up to 1 MiB")
        target.parent.mkdir(exist_ok=True)
        shutil.copyfile(src, target)
        target.chmod(0o644)


def invocation(base, name, command):
    args = ["docker", "run", "--rm", "--name", name, "--pull=never",
            "--network=none", "--read-only", "--user=65534:65534",
            "--cap-drop=ALL", "--security-opt=no-new-privileges=true",
            "--pids-limit=64", "--cpus=1", "--memory=512m", "--memory-swap=512m",
            "--log-driver=none", "--workdir=/work",
            "--tmpfs=/work:rw,nosuid,nodev,noexec,size=256m,mode=1777",
            "--tmpfs=/tmp:rw,nosuid,nodev,noexec,size=64m,mode=1777"]
    for folder in ("snapshot", "draft"):
        args.extend(["--mount", f"type=bind,src={base / folder},dst=/{folder},readonly"])
    # Docker client proxy defaults can contain credentials.
    for key in ("HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY", "NO_PROXY", "FTP_PROXY"):
        args.extend(["--env", key + "=", "--env", key.lower() + "="])
    return [*args, IMAGE, *command]


def capture(base, command):
    name = "wmas-test-" + uuid.uuid4().hex
    args = invocation(base, name, command)
    with subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT) as proc:
        timer = threading.Timer(200, proc.kill)
        timer.start()
        try:
            output = proc.stdout.read(LIMIT + 1)
            if len(output) > LIMIT:
                raise ValueError("sandbox output exceeded 1 MiB")
            status = proc.wait()
        finally:
            timer.cancel()
            if proc.poll() is None or proc.returncode != 0:
                proc.kill()
                subprocess.run(["docker", "rm", "-f", name], timeout=15,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    # Render untrusted output as text without terminal controls.
    return status, "".join(c if c.isprintable() or c in "\n\t" else "?"
                  for c in output.decode("utf-8", "replace"))


def execute(base, command):
    status, text = capture(base, command)
    print(text)
    print(f"Sandbox exit {status}", flush=True)
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pin", required=True)
    parser.add_argument("--file", nargs=2, action="append", default=[], metavar=("DEST", "SOURCE"))
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if len(args.command) < 2 or args.command[0] != "--":
        parser.error("supply -- followed by the test command")
    if not shutil.which("docker"):
        parser.error("Docker unavailable. Sandbox required. No host fallback.")
    with tempfile.TemporaryDirectory(prefix="wmas-test-") as folder:
        base = Path(folder).resolve()
        if any(c in str(base) for c in ',"'):
            parser.error("unsupported temporary directory for Docker mounts")
        stage(args.pin, args.file, base)
        print("Testing main", args.pin, args.command[1:], flush=True)
        return execute(base, args.command[1:])


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, subprocess.SubprocessError, tarfile.TarError) as exc:
        sys.exit(f"Sandbox failed: {exc}")
