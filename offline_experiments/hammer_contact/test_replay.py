import unittest
from replay import report, screen


def frame(ms, force=-12., speed=-3., gap=10.):
    return dict(robot_ms=ms, monotonic_ns=ms*1_000_000, robot_mode="Move", command_sequence=9,
                ee_base_m=[0., 0., .12+speed*ms/1e6], tcp_z_error_mm=gap,
                O_F_ext_hat_K=[0., 0., force, 0., 0., 0.], current_errors=[])


class ReplayTests(unittest.TestCase):
    def test_persistent_slow_descent(self):
        rows = [frame(t) for t in range(0, 101, 20)]
        rows[-1]["current_errors"] = ["cartesian_reflex"]
        hits, stop = screen(rows, 8)
        self.assertEqual([i for i, _ in hits], [3, 4])
        self.assertEqual(stop, 5)
        out = list(report(dict(policy="panda-hammer-test", samples=rows)))
        self.assertEqual(out[2]["device_lead_ms"], 40)
        self.assertIsNone(out[-1]["device_lead_ms"])

    def test_closure_lift_descent_and_single_spike(self):
        for params in (dict(force=6.), dict(gap=-8.), dict(speed=-20.), dict(speed=12.)):
            rows = [frame(t, **params) for t in range(0, 160, 20)]
            self.assertFalse(screen(rows, 8)[0])
        rows = [frame(t, force=-20. if t == 80 else 5.) for t in range(0, 160, 20)]
        self.assertFalse(screen(rows, 8)[0])

    def test_bad_samples_and_gap_reset_persistence(self):
        for middle in (frame(40), frame(60, force=float("nan")), frame(60, gap=None),
                       dict(frame(60), command_sequence=None), dict(frame(60), O_F_ext_hat_K=None)):
            self.assertFalse(screen([frame(0),frame(20),frame(40),middle,frame(80)], 8)[0])
        self.assertFalse(screen([frame(t) for t in (0,20,40,120,140)], 8)[0])

    def test_fault_is_not_a_predictor(self):
        rows = [frame(t) for t in range(0, 180, 20)]
        rows[3]["cartesian_collision"] = [0,0,2,0,0,0]
        self.assertEqual(screen(rows, 8), ([], 3))
