import unittest
from unittest.mock import patch
import verify


class VerificationTests(unittest.TestCase):
    def test_coverage(self):
        rows = verify.registry()
        verify.preflight(rows)
        self.assertIn("rtl/cdc_fifo.sv", rows["rtl:stream_stall"][2])
        rows.pop("rtl:fifo_min")
        with self.assertRaises(ValueError):
            verify.preflight(rows)

    def test_one_target(self):
        with patch("verify.subprocess.call", return_value=9) as run:
            self.assertEqual(verify.replay("rtl:adpcm", verify.registry()["rtl:adpcm"]), 9)
            run.assert_called_once_with(["make", "-C", "tb", "adpcm", "STRESS=500",
                                         "SIM=icarus"], cwd=verify.ROOT)

    def test_quick_only_runs_units(self):
        with patch("verify.preflight"), patch("verify.subprocess.run") as run:
            verify.quick(verify.registry())
            self.assertTrue(run.called)
            for call in run.call_args_list:
                self.assertEqual(call.args[0][1:4], ["-m", "unittest", "discover"])

class CloudTests(unittest.TestCase):
    def test_timer_before_replay_and_always_stop(self):
        import gcp_verify
        for failure in (1, 2, None):
            events = []

            def record(call):
                events.append(call)
                if len(events) - 1 == failure:
                    raise RuntimeError("injected SSH error")

            with patch("gcp_verify.power", side_effect=record), patch("gcp_verify.ssh", side_effect=record):
                try:
                    gcp_verify.replay("rtl:example", "a" * 40)
                except RuntimeError:
                    self.assertIsNotNone(failure)
            self.assertEqual(events[:2], ["start", "sudo shutdown -h +120"])
            self.assertEqual(events[-1], "stop")
            self.assertEqual(len(events), 3 if failure == 1 else 4)
            if failure != 1:
                self.assertIn("a" * 40, events[2])
                self.assertTrue(events[2].endswith("check rtl:example"))
