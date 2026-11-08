import unittest

from wheel_leg_serial import analyze_lines


class AnalyzeLinesTest(unittest.TestCase):
    def test_success_markers(self):
        lines = [
            "MOT: Align sensor.",
            "MOT: sensor_direction==CW",
            "MOT: PP check: OK!",
            "MOT: Zero elec. angle: 5.24",
            "MOT: Ready.",
        ]
        events, summary = analyze_lines(lines)
        self.assertEqual(len(events), 5)
        self.assertEqual(summary["verdict"], "self-test-markers-passed")

    def test_failure_markers(self):
        lines = [
            "MOT: Align sensor.",
            "MOT: Failed to notice movement",
            "MOT: Init FOC failed.",
        ]
        _, summary = analyze_lines(lines)
        self.assertEqual(summary["verdict"], "attention-required")
        self.assertEqual(summary["counts"]["foc_failed"], 1)

    def test_captures_estimated_pole_pairs(self):
        events, _ = analyze_lines(["MOT: PP check: fail - estimated pp: 12.00"])
        self.assertEqual(events[0].value, "12.00")


if __name__ == "__main__":
    unittest.main()

