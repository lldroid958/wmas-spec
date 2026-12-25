"""Offline Qwen Code permission probe. Only localhost, dummy auth and mock tests."""
import http.server
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.qwen import author, launch


def fixture():
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        (root / "draft").mkdir()
        author.run.capture = lambda base, argv: (0, "probe passed")
        author.server(root, "probe", ["tb/probe.py"]).run()


@unittest.skipUnless(os.name == "nt", "Windows Qwen Code client")
class ClientTest(unittest.TestCase):
    def test_tools(self):
        requests = []
        actions = [("write_draft", {"path": "tb/probe.py", "source": "print(1)"}),
                   ("read_draft", {"path": "tb/probe.py"}),
                   ("run_test", {"script": "python tb/probe.py"})]

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                tools = [t["function"]["name"] for t in data.get("tools", [])]
                index = len(requests)
                requests.append((tools, data["messages"][-1]["content"]))
                message = {"role": "assistant", "content": "done"}
                if index < len(actions):
                    suffix, args = actions[index]
                    tool = next((n for n in tools if n.endswith(suffix)), None)
                    if tool:
                        message["tool_calls"] = [{"id": "call_" + str(index), "type": "function",
                            "function": {"name": tool, "arguments": json.dumps(args)}}]
                finish = "tool_calls" if "tool_calls" in message else "stop"
                response = {"id": "probe", "model": "probe", "created": 1,
                            "choices": [{"index": 0, "delta": message, "finish_reason": None}]}
                first = json.dumps(response)
                response["choices"][0].update(delta={}, finish_reason=finish)
                output = f"data: {first}\n\ndata: {json.dumps(response)}\n\ndata: [DONE]\n\n".encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Content-Length", str(len(output)))
                self.end_headers()
                self.wfile.write(output)

        with tempfile.TemporaryDirectory() as folder, http.server.HTTPServer(("127.0.0.1", 0), Handler) as api:
            threading.Thread(target=api.serve_forever, daemon=True).start()
            env = {key: os.environ[key] for key in ("SystemRoot", "PATH", "TEMP", "TMP", "ComSpec")}
            env.update(HOME=folder, USERPROFILE=folder, APPDATA=folder, LOCALAPPDATA=folder)
            opts = launch.options("probe", ["tb/probe.py"])
            i = opts.index("--mcp-config") + 1
            config = json.loads(opts[i])
            config["wmas"]["args"] = ["-I", str(Path(__file__).resolve())]
            opts[i] = json.dumps(config)
            try:
                cli = subprocess.run([*launch.client(), *opts, "--auth-type", "openai",
                    "--openai-api-key", "dummy", "--model", "probe",
                    "--openai-base-url", f"http://127.0.0.1:{api.server_port}/v1", "-p", "probe"],
                    cwd=folder, env=env, capture_output=True, timeout=60)
            finally:
                api.shutdown()
            self.assertEqual(cli.returncode, 0, cli.stderr[-500:])
            self.assertTrue(requests, cli.stderr[-500:])
            for names, _ in requests:
                self.assertEqual(sorted(names), ["mcp__wmas__read_draft", "mcp__wmas__run_test",
                                                 "mcp__wmas__write_draft"])
            self.assertEqual(len(requests), 4)
            self.assertIn("tb/probe.py", str(requests[1][1]))
            self.assertIn("print(1)", str(requests[2][1]))
            self.assertIn("probe passed", str(requests[-1][1]), str(requests)[-600:])


if __name__ == "__main__":
    fixture()
