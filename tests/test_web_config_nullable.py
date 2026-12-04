"""Nullable parameter controls retain the domain configuration's None semantics."""

import unittest

from swarm.web_bridge.configuration import configure, plain


class NullableWebConfigurationTests(unittest.TestCase):
    def test_repeat_period_can_be_cleared_without_changing_stage_edges(self):
        base = configure("switch_subspace_four_line")
        value = plain(base)
        value["topology"]["repeat_period_s"] = None
        restored = configure("switch_subspace_four_line", value)
        self.assertIsNone(restored.topology.repeat_period_s)
        self.assertEqual(restored.topology.stages, base.topology.stages)
        self.assertEqual(configure("switch_subspace_four_line").topology.repeat_period_s,
                         base.topology.repeat_period_s)

    def test_optional_pid_output_limit_can_be_cleared(self):
        restored = configure("bearing_three", {
            "ground_vehicle_control": {"projected_speed_pid": {"output_limit": None}},
        })
        self.assertIsNone(restored.ground_vehicle_control.projected_speed_pid.output_limit)

    def test_required_numeric_fields_cannot_be_cleared(self):
        with self.assertRaises(ValueError):
            configure("bearing_three", {"runtime": {"control_hz": None}})

    def test_unknown_task_fields_are_rejected(self):
        with self.assertRaises(ValueError):
            configure("flyingwing", {"subspace_control": {"task_feedback": {"invalid": True}}})


if __name__ == "__main__":
    unittest.main()
