import unittest

from wmas_ref.ctrl_plane import RemapFixed, RemapStateMachine


class TestCtrlPlaneFixed(unittest.TestCase):
    def test_decision_equivalence_with_float(self) -> None:
        seqs = [
            [25.0] * 10 + [15.0] * 30 + [26.0] * 150 + [15.0] * 150,
            [20.0] * 5 + [10.0] * 120 + [22.0] * 120,
            [30.0] * 50,
        ]
        for seq in seqs:
            rf = RemapStateMachine(seq[0])
            fx = RemapFixed(seq[0])
            for x in seq:
                self.assertEqual(fx.update(x), rf.update(x))
            self.assertEqual((fx.swaps, fx.returns), (rf.swaps, rf.returns))


if __name__ == "__main__":
    unittest.main()
