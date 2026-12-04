"""Web time functions retain the existing planner and metadata interfaces."""

from dataclasses import asdict
import json
from pathlib import Path
import unittest

from swarm.application.bootstrap import _metadata_value
from swarm.domain.subspace import evaluate_task_coefficients
from swarm.web_bridge.configuration import configure, plain
from swarm.web_bridge.time_configuration import restore_coefficients


def segments(curve="cosine", ramp=0.5, repeat=None):
    return {"$time_function": {"kind": "segments", "repeat_s": repeat, "segments": [
        {"start_s": 1, "end_s": 3, "value": 0.2, "ramp_s": ramp, "curve": curve}]}}


def sine():
    return {"$time_function": {"kind": "sine", "start_s": 1, "end_s": 5,
                               "offset": 0.01, "amplitude": 0.1, "period_s": 2, "phase_rad": 0}}


class WebTimeFunctionTests(unittest.TestCase):
    def test_all_ramps_boundaries_gaps_and_negative_values(self):
        for curve, ramp, quarter in [("step", 0, 0.2), ("linear", 0.5, 0.1), ("cosine", 0.5, 0.1)]:
            with self.subTest(curve=curve):
                raw = segments(curve, ramp)
                raw["$time_function"]["segments"].append(
                    {"start_s": 4, "end_s": 5, "value": -0.1, "ramp_s": 0, "curve": "step"})
                fn = restore_coefficients((), [raw])[0]
                for t in (-1, 0, 3, 3.5, 5):
                    self.assertEqual(fn(t), 0)
                self.assertAlmostEqual(fn(1.25), quarter)
                self.assertAlmostEqual(fn(2.75), quarter)
                self.assertEqual(fn(2), 0.2)
                self.assertEqual(fn(4), -0.1)

    def test_repeat_and_sine_start_end_phase(self):
        fn = restore_coefficients((), [segments("linear", 0.5, 4)])[0]
        for t in (1.25, 5.25, 9.25):
            self.assertAlmostEqual(fn(t), 0.1)
        self.assertEqual(fn(4), 0)
        wave = restore_coefficients((), [sine()])[0]
        self.assertEqual(wave(0.99), 0)
        self.assertAlmostEqual(wave(1.5), 0.11)
        self.assertAlmostEqual(wave(2.5), -0.09)
        self.assertEqual(wave(5), 0)
        raw = sine()
        raw["$time_function"].update(end_s=None, phase_rad=1.5707963267948966)
        self.assertAlmostEqual(restore_coefficients((), [raw])[0](1), 0.11)

    def test_real_config_roundtrip_planner_and_metadata_without_source_changes(self):
        path = Path(__file__).resolve().parents[1] / "configs/subspace_four_square.py"
        before = path.read_bytes()
        raw = plain(configure("subspace_four_square"))
        original = raw["subspace_control"]["coefficients"][2]
        raw["subspace_control"]["coefficients"] = [segments(), sine(), original]
        restored = configure("subspace_four_square", raw)
        self.assertEqual(plain(restored), raw)
        self.assertEqual(plain(configure("subspace_four_square", plain(restored))), raw)
        values = evaluate_task_coefficients(restored.subspace_control.coefficients, 3, 1.5)
        self.assertAlmostEqual(values[0], 0.2)
        self.assertAlmostEqual(values[1], 0.11)
        metadata = json.loads(json.dumps(_metadata_value(asdict(restored))))
        self.assertEqual(metadata["subspace_control"]["coefficients"][0]["time_function"], raw["subspace_control"]["coefficients"][0]["$time_function"])
        self.assertEqual(path.read_bytes(), before)

    def test_fixed_replacement_and_original_reference_restore(self):
        original = plain(configure("subspace_four_square"))
        raw = plain(configure("subspace_four_square"))
        raw["subspace_control"]["coefficients"] = [0.1, 0, -0.1]
        self.assertEqual(configure("subspace_four_square", raw).subspace_control.coefficients, (0.1, 0, -0.1))
        self.assertEqual(plain(configure("subspace_four_square", original)), original)
        raw["subspace_control"]["coefficients"][0] = {"$callable": "os.system"}
        with self.assertRaises(ValueError):
            configure("subspace_four_square", raw)

    def test_invalid_specs_are_rejected(self):
        bad = []
        for patch in [{"start_s": -1}, {"end_s": 0}, {"ramp_s": 2}, {"curve": "eval"},
                      {"value": True}, {"value": float("inf")}, {"value": "0.2"}, {"code": "x"}]:
            value = segments()
            value["$time_function"]["segments"][0].update(patch)
            bad.append(value)
        for patch in [{"repeat_s": 2}, {"repeat_s": 0}, {"segments": []}, {"kind": "eval"},
                      {"segments": [segments()["$time_function"]["segments"][0]] * 129}]:
            value = segments()
            value["$time_function"].update(patch)
            bad.append(value)
        for patch in [{"period_s": 0}, {"end_s": 1}, {"start_s": -1}, {"amplitude": True}]:
            value = sine()
            value["$time_function"].update(patch)
            bad.append(value)
        bad += [{"$time_function": None}, {"$callable": "os.system"}, {"kind": "sine"}, True, "exec('x')"]
        for raw in bad:
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                restore_coefficients((), [raw])

    def test_overlaps_feedback_conflict_and_mode_count_still_rejected(self):
        raw = segments()
        raw["$time_function"]["segments"] *= 2
        with self.assertRaises(ValueError):
            restore_coefficients((), [raw])
        with self.assertRaises(ValueError):
            configure("flyingwing", {"subspace_control": {"coefficients": [segments()] * 6}})
        with self.assertRaises(ValueError):
            configure("subspace_four_square", {"subspace_control": {"coefficients": [segments()]}})


if __name__ == "__main__":
    unittest.main()
