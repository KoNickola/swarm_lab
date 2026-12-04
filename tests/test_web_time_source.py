"""Source schedules expose editable parameters while retaining original callables."""

from copy import deepcopy
from math import inf
from pathlib import Path
import unittest
from numpy import nextafter

from swarm.web_bridge.configuration import configure, module_names, plain
from swarm.web_bridge.time_configuration import TimeCoefficient, restore_coefficients
from swarm.web_bridge.time_source import describe_time_function


_CALLS = []


def _unsupported_call(time_s):
    _CALLS.append(time_s)
    return time_s


def _closed_upper(time_s):
    if time_s <= 3:
        return 0
    return 1


def _dynamic_value(time_s):
    return time_s * time_s


class WebTimeSourceTests(unittest.TestCase):
    def test_current_scalar_schedules_match_originals_at_every_boundary_and_interiors(self):
        count = 0
        for name in module_names():
            base = configure(name)
            coefficients = base.subspace_control.coefficients
            if not isinstance(coefficients, (list, tuple)):
                continue
            for original in coefficients:
                if not callable(original):
                    continue
                with self.subTest(module=name, function=original.__qualname__):
                    schedule = describe_time_function(original)
                    self.assertIsNotNone(schedule)
                    function = TimeCoefficient(schedule)
                    points = [i / 20 for i in range(2001)]
                    for segment in schedule["segments"]:
                        for bound in (segment["start_s"], segment["end_s"]):
                            if bound is not None:
                                points.extend((max(0, nextafter(bound, -inf)), bound, nextafter(bound, inf)))
                    for time_s in points:
                        self.assertEqual(function(time_s), original(time_s), (original, time_s))
                    count += 1
        self.assertGreater(count, 0)

    def test_unedited_enriched_and_legacy_references_retain_function_identity(self):
        base = configure("subspace_four_square")
        raw = plain(base)
        rebuilt = configure("subspace_four_square", raw)
        for original, restored in zip(base.subspace_control.coefficients, rebuilt.subspace_control.coefficients):
            self.assertIs(restored, original)
        raw["subspace_control"]["coefficients"] = [
            {"$callable": item["$callable"]} for item in raw["subspace_control"]["coefficients"]]
        rebuilt = configure("subspace_four_square", raw)
        for original, restored in zip(base.subspace_control.coefficients, rebuilt.subspace_control.coefficients):
            self.assertIs(restored, original)

    def test_direct_parameter_edits_apply_and_roundtrip_without_changing_files(self):
        root = Path(__file__).resolve().parents[1]
        paths = list((root / "configs").glob("*.py")) + list((root / "task_programs").glob("*.py"))
        before = [path.read_bytes() for path in paths]
        base = configure("subspace_four_square")
        raw = plain(base)
        coefficient = raw["subspace_control"]["coefficients"][0]
        self.assertEqual(coefficient["$time_function"]["segments"][1]["value"], -0.2)
        coefficient["$time_function"]["segments"][1]["value"] = -0.12
        rebuilt = configure("subspace_four_square", raw)
        self.assertEqual(rebuilt.subspace_control.coefficients[0](6), -0.12)
        self.assertIs(rebuilt.subspace_control.coefficients[1], base.subspace_control.coefficients[1])
        self.assertEqual(plain(configure("subspace_four_square", plain(rebuilt))), plain(rebuilt))
        self.assertEqual([path.read_bytes() for path in paths], before)

    def test_shifted_start_and_unbounded_last_interval_retain_actual_values(self):
        rectangle = plain(configure("subspace_four_rectangle"))
        schedule = rectangle["subspace_control"]["coefficients"][1]["$time_function"]
        self.assertEqual(schedule["segments"][1], {
            "start_s": 20, "end_s": 23, "value": -0.2, "curve": "step", "ramp_s": 0})
        seven = plain(configure("subspace_seven"))
        schedule = seven["subspace_control"]["coefficients"][0]["$time_function"]
        self.assertIsNone(schedule["segments"][-1]["end_s"])
        self.assertEqual(TimeCoefficient(schedule)(10000), 0.2)

    def test_unsupported_source_is_not_called_or_approximated(self):
        for function in (_unsupported_call, _closed_upper, _dynamic_value):
            old_module = function.__module__
            function.__module__ = "configs.fixture"
            try:
                self.assertIsNone(describe_time_function(function))
            finally:
                function.__module__ = old_module
        self.assertEqual(_CALLS, [])

    def test_unbounded_segments_cannot_repeat_or_precede_other_segments(self):
        schedule = plain(configure("subspace_seven"))["subspace_control"]["coefficients"][0]["$time_function"]
        for patch in ({"repeat_s": 10}, {"segments": schedule["segments"] + [schedule["segments"][0]]}):
            invalid = deepcopy(schedule)
            invalid.update(patch)
            with self.assertRaises(ValueError):
                restore_coefficients((), [{"$time_function": invalid}])
        original = configure("subspace_four_square").subspace_control.coefficients
        forged = plain(original)[0]
        forged["$callable"] = "os.system"
        with self.assertRaises(ValueError):
            restore_coefficients(original, [forged])


if __name__ == "__main__":
    unittest.main()
