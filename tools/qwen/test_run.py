"""Unit checks plus a Docker integration check enabled by WMAS_TEST_DOCKER=1."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from tools.qwen import run


class SandboxTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name).resolve()
        self.pin = run.git("rev-parse", "origin/main").decode().strip()

    def test_export(self):
        run.stage(self.pin, [("tb/test_draft.py", __file__)], self.base)
        snapshot = self.base / "snapshot"
        self.assertTrue((snapshot / "params/reconciliation.yaml").is_file())
        for excluded in (".git", "handoff", "tb/test_draft.py"):
            self.assertFalse((snapshot / excluded).exists())
        self.assertEqual((self.base / "draft/tb/test_draft.py").read_bytes(),
                         Path(__file__).read_bytes())

    def test_reject_paths(self):
        for dest in ("../escape.py", "tb/../file.py", "rtl/file.sv", "tools/derive_check.py"):
            with self.subTest(dest=dest), tempfile.TemporaryDirectory() as folder:
                with self.assertRaises(ValueError):
                    run.stage(self.pin, [(dest, __file__)], Path(folder))

    def test_pin(self):
        with self.assertRaises(ValueError):
            run.stage("HEAD", [], self.base)
        with patch.object(run, "git", side_effect=subprocess.CalledProcessError(1, "git")) as git:
            with self.assertRaises(subprocess.CalledProcessError):
                run.stage(self.pin, [], self.base)
            git.assert_called_once_with("merge-base", "--is-ancestor", self.pin,
                                        "refs/remotes/origin/main")

    def test_docker_required(self):
        with patch("sys.argv", ["run.py", "--pin", self.pin, "--", "python", "-V"]), \
                patch("shutil.which", return_value=None), patch.object(run, "execute") as execute:
            with self.assertRaises(SystemExit) as error:
                run.main()
            self.assertEqual(error.exception.code, 2)
            execute.assert_not_called()

    def test_command_boundary(self):
        cmd = run.invocation(self.base, "test", ["--privileged"])
        self.assertEqual(cmd[-2:], [run.IMAGE, "--privileged"])
        for flag in ("--network=none", "--read-only", "--cap-drop=ALL", "--user=65534:65534",
                     "--security-opt=no-new-privileges=true", "--rm", "--pull=never"):
            self.assertIn(flag, cmd)
        self.assertEqual(sum(arg.endswith(",readonly") for arg in cmd), 2)

    @unittest.skipUnless(os.getenv("WMAS_TEST_DOCKER") == "1", "requires local Docker image")
    def test_live(self):
        draft = self.base / "probe.sv"
        draft.write_text('module probe; initial $display("PASS"); endmodule\n')
        run.stage(self.pin, [("tb/probe.sv", draft)], self.base)
        script = """
            test "$(id -u)" = 65534
            test ! -e /var/run/docker.sock
            test ! -e /work/.git
            test ! -e /work/handoff
            test "$(ls /sys/class/net)" = lo
            test -z "$HTTP_PROXY$HTTPS_PROXY$GITHUB_TOKEN"
            ! touch /snapshot/forbidden || exit 1
            ! touch /draft/forbidden || exit 1
            python -m py_compile tools/derive_check.py
            python tools/derive_check.py
            iverilog -g2012 -s probe -o /tmp/probe.vvp tb/probe.sv
            vvp /tmp/probe.vvp | grep -x PASS
            touch /work/ephemeral
        """
        self.assertEqual(run.execute(self.base, ["bash", "-ec", script]), 0)
        self.assertEqual(run.execute(self.base, ["bash", "-c",
                                                 "test -e /work/ephemeral || exit 17"]), 17)


if __name__ == "__main__":
    unittest.main()
