"""Launch the pinned Windows Qwen Code CLI with a task-scoped MCP server."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

if __package__:
    from . import author, run
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import author
    import run


def client():
    install = Path(os.environ["LOCALAPPDATA"]) / "qwen-code/qwen-code"
    # Pass arguments to node.exe directly. Never pass inline configuration through cmd.exe.
    return [str(install / "node/node.exe"), str(install / "lib/cli-entry.js")]


def options(pin, paths):
    args = ["-I", str(Path(author.__file__).resolve()), "--pin", pin]
    for path in paths:
        args.extend(["--allow", path])
    return ["--bare", "--exclude-tools", "skill", "tool_search", "tool_call",
            "edit", "grep_search", "read_file", "write_file", "glob", "run_shell_command",
            "web_fetch", "web_search", "list_directory", "read_many_files", "shell",
            "agent", "enter_worktree", "exit_worktree", "get_goal", "list_agents",
            "prune_tool_result", "record_artifact", "report_findings", "send_message",
            "task_stop", "update_goal", "--allowed-mcp-server-names", "wmas",
            "--mcp-config", json.dumps({"wmas": {"command": sys.executable,
                "args": args, "trust": True, "timeout": 230000}}),
            "--approval-mode", "default", "--advisor", "off"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pin", required=True)
    parser.add_argument("--allow", action="append", required=True)
    parser.add_argument("--brief", type=Path, required=True)
    args = parser.parse_args()
    author.check_engine()
    with tempfile.TemporaryDirectory(prefix="wmas-client-") as folder:
        root = Path(folder)
        run.stage(args.pin, [], root)
        author.approved(root, args.allow)
        cwd = root / "client"
        cwd.mkdir()
        cli = client()
        if subprocess.check_output([*cli, "--version"], text=True, cwd=cwd).strip() != "0.31.0":
            parser.error("Recheck tool permissions before using a different Qwen Code version")
        prompt = (f"Public main {args.pin}. Approved new drafts: {', '.join(args.allow)}. "
                  "Use only WMAS write_draft, read_draft and run_test. Fix failures and "
                  "retest. Return complete final files, SHA-256s, commands, actual outcomes "
                  "and unverified items. Stop if tools are unavailable.\n\n"
                  + args.brief.read_text(encoding="utf-8"))
        return subprocess.run([*cli, *options(args.pin, args.allow),
                               "--auth-type", "qwen-subscription", "-p", "Follow the supplied brief."],
                              cwd=cwd, input=prompt.encode()).returncode


if __name__ == "__main__":
    sys.exit(main())
