"""Boundary tests and live end-to-end MCP draft correction."""
import hashlib
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from mcp.server.fastmcp.exceptions import ToolError
from tools.qwen import author, run


class AuthorTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        (self.base / "draft").mkdir()
        self.app = author.server(self.base, "pin", ["tb/probe.py"])

    def test_approval(self):
        (self.base / "snapshot/tb").mkdir(parents=True)
        (self.base / "snapshot/tb/existing.py").touch()
        for paths in ([], ["tools/NUL.py"], ["tb/existing.py"], ["tb/../x.py"],
                      ["tb/a.py", "tb/A.py"], ["rtl/module.sv"], ["C:/a.py"]):
            with self.subTest(paths=paths), self.assertRaises(ValueError):
                author.approved(self.base, paths)

    async def test_boundaries(self):
        for path, source in (("tb/other.py", "x"), ("../x.py", "x"),
                             ("tb/probe.py", "x" * (run.LIMIT + 1))):
            with self.assertRaises(ToolError):
                await self.app.call_tool("write_draft", dict(path=path, source=source))
        with self.assertRaises(ToolError):
            await self.app.call_tool("read_draft", dict(path="../x.py"))
        self.assertFalse(list((self.base / "draft").iterdir()))

    async def test_return_failed_command(self):
        with patch.object(run, "capture", return_value=(7, "simulation failed")) as capture:
            result = await self.app.call_tool("run_test", {"script": "exit 7"})
            capture.assert_called_once_with(self.base, ["bash", "-euo", "pipefail", "-c", "exit 7"])
            self.assertIn("exit 7", result[0].text)
            self.assertIn("simulation failed", result[0].text)

    def test_engine_required(self):
        with patch("shutil.which", return_value=None), self.assertRaises(ValueError):
            author.check_engine()
        with patch("shutil.which", return_value="docker.exe"), \
                patch("os.environ", {"DOCKER_HOST": "tcp://other"}), self.assertRaises(ValueError):
            author.check_engine()

    @unittest.skipUnless(os.getenv("WMAS_TEST_DOCKER") == "1", "requires local Docker image")
    async def test_live_session(self):
        pin = run.git("rev-parse", "origin/main").decode().strip()
        params = StdioServerParameters(command=sys.executable, args=[
            "-I", str(Path(author.__file__).resolve()), "--pin", pin,
            "--allow", "tb/probe.py", "--allow", "tb/probe.sv"])
        async with stdio_client(params) as (reader, writer), ClientSession(reader, writer) as client:
            await client.initialize()
            tools = await client.list_tools()
            self.assertEqual({t.name for t in tools.tools}, {"write_draft", "read_draft", "run_test"})

            async def call(name, **args):
                response = await client.call_tool(name, args)
                self.assertFalse(response.isError, response.content)
                return response.content[0].text

            await call("write_draft", path="tb/probe.py", source="raise SystemExit(7)")
            self.assertIn("exit 7", await call("run_test", script="python tb/probe.py"))
            source = "print('python passed')"
            await call("write_draft", path="tb/probe.py", source=source)
            self.assertEqual(await call("read_draft", path="tb/probe.py"), source)
            await call("write_draft", path="tb/probe.sv",
                       source='module probe; initial $display("icarus passed"); endmodule')
            result = await call("run_test", script="""
                test ! -e .git
                test ! -e /var/run/docker.sock
                test ! -w /draft/tb/probe.py
                test ! -w /snapshot/AGENTS.md
                test "$(ls /sys/class/net)" = lo
                python tb/probe.py
                iverilog -g2012 -o /tmp/probe.vvp tb/probe.sv
                vvp /tmp/probe.vvp
                echo altered > tb/probe.py
            """)
            for expected in ("exit 0", "python passed", "icarus passed",
                             hashlib.sha256(source.encode()).hexdigest()):
                self.assertIn(expected, result)
            self.assertIn("python passed", await call("run_test", script="python tb/probe.py"))
            blocked = await client.call_tool("write_draft", {"path": "tb/other.py", "source": "x"})
            self.assertTrue(blocked.isError)
