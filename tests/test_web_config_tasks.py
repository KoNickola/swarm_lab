"""Task UI payloads restore domain objects without modifying experiment modules."""

from pathlib import Path
import unittest

from swarm.domain.tasks import (
    Delay, EdgeLengthGoal, Hold, NodePositionGoal, Parallel, ProjectedDistanceGoal,
    RelativePositionGoal, Release, Sequence, TaskFeedbackConfig,
)
from swarm.web_bridge.configuration import configure, plain
from swarm.web_bridge.task_configuration import restore_task_feedback


class WebTaskConfigurationTests(unittest.TestCase):
    def test_original_flyingwing_program_can_be_edited_without_changing_files(self):
        root = Path(__file__).resolve().parents[1]
        paths = [root / "configs/flyingwing.py", root / "task_programs/flyingwing_goals.py"]
        before = [path.read_bytes() for path in paths]
        base = configure("flyingwing")
        value = plain(base)
        task = value["subspace_control"]["task_feedback"]
        task["mode_speed_limit"] = 0.15
        anchor = task["program"]["children"][0]["children"][0]
        anchor["target"] = [0.4, 0.2]
        anchor["timeout_s"] = None
        task["program"]["children"][1]["seconds"] = 3
        restored = configure("flyingwing", value)
        self.assertIsInstance(restored.subspace_control.task_feedback.program, Sequence)
        goal = restored.subspace_control.task_feedback.program.children[0].children[0]
        self.assertEqual(goal.target, (0.4, 0.2))
        self.assertIsNone(goal.timeout_s)
        self.assertEqual(restored.subspace_control.task_feedback.mode_speed_limit, 0.15)
        self.assertEqual(restored.topology, base.topology)
        self.assertEqual([path.read_bytes() for path in paths], before)
        self.assertEqual(plain(configure("flyingwing")), plain(base))

    def test_every_supported_node_round_trips_and_retains_domain_types(self):
        program = Sequence((
            NodePositionGoal(id="node", node_id="car3", target=(0,)),
            RelativePositionGoal(id="relative", source_id="car1", target_id="car2", target=(1, 0)),
            EdgeLengthGoal(id="length", source_id="car1", target_id="car3", target=0.5),
            ProjectedDistanceGoal(id="projection", source_id="car1", target_id="car3", axis=(1, 0), target=-0.3),
            Delay(1), Hold(2), Release(("projection",)),
            Parallel((Delay(1), Delay(2))),
        ))
        # A single-axis node target has one coordinate.
        program = Sequence((NodePositionGoal(id="node", node_id="car3", axes=(0,), target=(0,)), *program.children[1:]))
        raw = plain(TaskFeedbackConfig(program))
        decoded = restore_task_feedback(raw)
        self.assertEqual(plain(decoded), raw)
        restored = configure("flyingwing", {"subspace_control": {"task_feedback": raw}})
        self.assertIsInstance(restored.subspace_control.task_feedback.program.children[2], EdgeLengthGoal)

    def test_can_enable_task_on_a_config_without_modes(self):
        base = configure("switch_subspace_four_line")
        modes = [tuple((1, 0) for _ in base.vehicles), tuple((0, 1) for _ in base.vehicles)]
        task = plain(TaskFeedbackConfig(Sequence((Delay(1),))))
        restored = configure("switch_subspace_four_line", {"subspace_control": {
            "modes": modes, "coefficients": [], "task_feedback": task}})
        self.assertIsNotNone(restored.subspace_control.task_feedback)
        self.assertIsNone(base.subspace_control.modes)

    def test_can_switch_from_original_time_functions_to_task_and_back(self):
        base = configure("subspace_four_square")
        task = plain(TaskFeedbackConfig(Sequence((Delay(1),))))
        closed = configure("subspace_four_square", {"subspace_control": {
            "coefficients": [], "task_feedback": task}})
        self.assertEqual(closed.subspace_control.coefficients, ())
        self.assertIsNotNone(closed.subspace_control.task_feedback)
        restored = configure("subspace_four_square", {"subspace_control": {
            "task_feedback": None, "coefficients": plain(base.subspace_control.coefficients)}})
        self.assertIsNone(restored.subspace_control.task_feedback)
        for original, actual in zip(base.subspace_control.coefficients, restored.subspace_control.coefficients):
            self.assertEqual(actual, original)

    def test_rejects_code_unknown_kinds_fields_and_wrong_numeric_types(self):
        bad = [
            {"kind": "eval", "code": "os.system('x')"},
            {"kind": "delay", "seconds": {"$callable": "os.system"}},
            {"kind": "delay", "seconds": True},
            {"kind": "delay", "seconds": "1"},
            {"kind": "delay", "seconds": 1, "command": "move"},
            {"kind": "release", "goal_ids": [1]},
            {"kind": "node_position", "id": "n", "node_id": "car3", "target": [0, True]},
            {"kind": "node_position", "id": "n", "node_id": "car3", "axes": [0.5], "target": [0]},
        ]
        for program in bad:
            with self.subTest(program=program), self.assertRaises(ValueError):
                configure("flyingwing", {"subspace_control": {"task_feedback": {"program": program}}})

    def test_domain_rules_still_reject_invalid_programs_and_modes(self):
        bad = [Sequence(()), Parallel((Hold(1),)),
               NodePositionGoal(id="unknown", node_id="car99", target=(0, 0)),
               ProjectedDistanceGoal(id="zero", source_id="car1", target_id="car2", axis=(0, 0), target=1),
               Parallel((NodePositionGoal(id="same", node_id="car1", target=(0, 0)),
                         NodePositionGoal(id="same", node_id="car2", target=(0, 0))))]
        for program in bad:
            with self.subTest(program=program), self.assertRaises(ValueError):
                configure("flyingwing", {"subspace_control": {"task_feedback": plain(TaskFeedbackConfig(program))}})
        value = plain(configure("flyingwing"))
        value["subspace_control"]["modes"][0][0][0] += 1
        with self.assertRaises(ValueError):
            configure("flyingwing", value)

    def test_program_depth_and_size_are_bounded(self):
        node = {"kind": "delay", "seconds": 1}
        for _ in range(18):
            node = {"kind": "sequence", "children": [node]}
        for program in (node, {"kind": "sequence", "children": [{"kind": "delay", "seconds": 1}] * 256}):
            with self.assertRaises(ValueError):
                restore_task_feedback({"program": program})


if __name__ == "__main__":
    unittest.main()
