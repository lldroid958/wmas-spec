"""Local stdio MCP tools for one Qwen task. No model-supplied host paths."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from threading import Lock

from mcp.server.fastmcp import FastMCP

if __package__:
    from . import run
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import run


def check_engine():
    docker = shutil.which("docker")
    if not docker or (os.name == "nt" and Path(docker).suffix.lower() != ".exe"):
        raise ValueError("Local Docker executable required. No host fallback.")
    if os.environ.get("DOCKER_HOST"):
        raise ValueError("Use a local Docker context without DOCKER_HOST")
    endpoint = subprocess.check_output(
        [docker, "context", "inspect", "--format", "{{.Endpoints.docker.Host}}"],
        text=True, timeout=15).strip()
    if not endpoint.startswith(("unix:///", "npipe:////./pipe/")):
        raise ValueError("Expected a local Docker context")
    subprocess.run([docker, "image", "inspect", run.IMAGE], stdout=subprocess.DEVNULL,
                   check=True, timeout=15)


def approved(base, paths):
    if not 1 <= len(paths) <= 16 or len(set(p.lower() for p in paths)) != len(paths):
        raise ValueError("Approve 1 to 16 distinct draft paths")
    for path in paths:
        if not re.fullmatch(r"(tb|tools)/[A-Za-z0-9_]+\.(sv|py)", path):
            raise ValueError("Expected a flat tb/ or tools/ Python or SystemVerilog path")
        if (base / "snapshot" / path).exists() or Path(path).stem.upper() in {
                "CON", "PRN", "AUX", "NUL", *("COM" + str(i) for i in range(10)),
                *("LPT" + str(i) for i in range(10))}:
            raise ValueError("Expected a new, non-reserved draft path")
    return {path: base / "draft" / path for path in paths}


def server(base, pin, paths):
    drafts = approved(base, paths)
    lock = Lock()
    app = FastMCP("wmas", log_level="WARNING")

    def manifest():
        return "\n".join(f"{path} {hashlib.sha256(file.read_bytes()).hexdigest()}"
                         for path, file in drafts.items() if file.exists())

    @app.tool(structured_output=False)
    def write_draft(path: str, source: str) -> str:
        """Create or replace one approved draft with complete UTF-8 source. Returns SHA-256s."""
        with lock:
            data = source.encode()
            if path not in drafts or not data or len(data) > run.LIMIT or b"\0" in data:
                raise ValueError("Expected approved path and 1 byte to 1 MiB of text")
            file = drafts[path]
            file.parent.mkdir(exist_ok=True)
            file.write_bytes(data)
            file.chmod(0o644)
            return manifest()

    @app.tool(structured_output=False)
    def read_draft(path: str) -> str:
        """Read back a draft exactly as written. Use run_test to inspect public source."""
        with lock:
            if path not in drafts or not drafts[path].is_file():
                raise ValueError("Unknown or unwritten draft")
            return drafts[path].read_bytes().decode()

    @app.tool(structured_output=False)
    def run_test(script: str) -> str:
        """Run an offline Bash script in fresh scratch with Python, iverilog and vvp.
        Only write_draft changes survive. Compile and simulate in the same call.
        """
        if not script.strip() or len(script.encode()) > 16000 or "\0" in script:
            raise ValueError("Expected a nonempty test script up to 16000 bytes")
        with lock:
            status, output = run.capture(base, ["bash", "-euo", "pipefail", "-c", script])
            return f"main {pin}\n{manifest()}\nexit {status}\n--- output ---\n{output}"

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pin", required=True)
    parser.add_argument("--allow", action="append", required=True)
    args = parser.parse_args()
    check_engine()
    with tempfile.TemporaryDirectory(prefix="wmas-author-") as folder:
        base = Path(folder).resolve()
        if any(c in str(base) for c in ',"'):
            raise ValueError("Invalid Docker mount directory")
        run.stage(args.pin, [], base)
        server(base, args.pin, args.allow).run(transport="stdio")


if __name__ == "__main__":
    main()
