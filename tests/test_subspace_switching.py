"""Scheduled edge activation, fixed weights, and four-peer line convergence."""

from dataclasses import replace
import unittest

import numpy as np

from configs.switch_subspace_four_line import CONFIG
from run_experiment import _load_config
from swarm.algorithms.subspace import SubspaceFormationController
from swarm.application.control_loop import ControlLoop
from swarm.application.planner_factory import build_swarm_planner
from swarm.domain.config import (
    SubspaceControlConfig,
    SubspaceEdgeConfig,
    SubspaceTopologyConfig,
    SubspaceTopologyStageConfig,
)
from swarm.domain.models import ActuationResult, MocapSnapshot, VehicleState
from swarm.domain.subspace import prepare_subspace, prepare_topology_schedule


def make_snapshot(points):
    return MocapSnapshot(0.0, {
        name: VehicleState(name, x=point[0], y=point[1],
                           z=point[2] if len(point) == 3 else 0.0, valid=True)
        for name, point in points.items()
    })


def make_controller(topology, control=None, space="planar_xy", ids=("a", "b")):
    return SubspaceFormationController(
        ids, topology, control or SubspaceControlConfig(), space, 100.0,
    )


def switching_topology(period=None):
    return SubspaceTopologyConfig(
        edges=(SubspaceEdgeConfig("a", "b", ((2, 0), (0, 0)), (.5, 0)),),
        stages=(
            SubspaceTopologyStageConfig(0.0, (("a", "b"),)),
            SubspaceTopologyStageConfig(.5, ()),
            SubspaceTopologyStageConfig(1.0, (("b", "a"),)),
        ),
        repeat_period_s=period,
    )


class TopologyScheduleTest(unittest.TestCase):
    def test_boundaries_final_hold_and_periodic_wrap(self):
        schedule = prepare_topology_schedule(switching_topology())
        for time_s, expected in ((0, 0), (.499, 0), (.5, 1), (.999, 1), (1, 2), (100, 2)):
            with self.subTest(time_s=time_s):
                self.assertEqual(schedule.select(time_s)[0], expected)
        periodic = prepare_topology_schedule(switching_topology(1.5))
        self.assertEqual(periodic.select(1.5), (0, (True,)))
        self.assertEqual(periodic.select(2.0), (1, (False,)))
        self.assertEqual(periodic.select(31.0), (2, (True,)))

    def test_invalid_schedule_rejected_by_controller_and_config(self):
        topology = switching_topology()
        invalid = [
            replace(topology, stages=(SubspaceTopologyStageConfig(.1, ()),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(-1, ()),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(float("nan"), ()),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(float("inf"), ()),)),
            replace(topology, stages=(SubspaceTopologyStageConfig("0", ()),)),
            replace(topology, stages=(topology.stages[0], topology.stages[0])),
            replace(topology, stages=(topology.stages[0], topology.stages[2], topology.stages[1])),
            replace(topology, stages=(SubspaceTopologyStageConfig(0, (("a", "c"),)),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(0, (("a", "a"),)),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(0, (("a", "b"), ("b", "a"))),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(0, ("ab",)),)),
            replace(topology, stages=(SubspaceTopologyStageConfig(0, None),)),
            replace(topology, stages=(object(),)),
            replace(topology, repeat_period_s=1.0),
            replace(topology, repeat_period_s=0),
            replace(topology, repeat_period_s=float("inf")),
            replace(topology, repeat_period_s=float("nan")),
            replace(topology, repeat_period_s="2"),
            replace(topology, stages=(), repeat_period_s=2.0),
        ]
        for invalid_topology in invalid:
            with self.subTest(topology=invalid_topology), self.assertRaises(ValueError):
                make_controller(invalid_topology)
        with self.assertRaisesRegex(ValueError, "unknown candidate"):
            replace(CONFIG, topology=replace(
                CONFIG.topology,
                stages=(SubspaceTopologyStageConfig(0, (("car1", "missing"),)),),
            )).validate()

    def test_all_candidate_edges_validate_even_when_inactive(self):
        topology = SubspaceTopologyConfig(
            edges=(SubspaceEdgeConfig("a", "b", ((-1, 0), (0, 0))),),
            stages=(SubspaceTopologyStageConfig(0, ()),),
        )
        with self.assertRaisesRegex(ValueError, "semidefinite"):
            make_controller(topology)
        topology = replace(topology, edges=(SubspaceEdgeConfig("a", "b", ((1, 0), (0, 0))),))
        control = SubspaceControlConfig(modes=(((1, 0), (0, 0)),), coefficients=(1,))
        with self.assertRaisesRegex(ValueError, "nullspace"):
            make_controller(topology, control)


class SwitchingFeedbackTest(unittest.TestCase):
    def test_static_feedback_and_metric_are_unchanged(self):
        topology = replace(switching_topology(), stages=())
        planner = make_controller(topology)
        result = planner.step(make_snapshot({"a": (0, 0), "b": (2, 3)}), .5)
        self.assertEqual(result.commands["a"].vx, 3)
        self.assertEqual(result.commands["b"].vx, -3)
        self.assertAlmostEqual(result.subspace_edge_rms, 1.5 / np.sqrt(13))
        self.assertTrue(result.subspace_samples[0].active)
        self.assertIsNone(result.subspace_topology_stage)

    def test_disable_restore_and_reset_keep_original_weights_and_bias(self):
        planner = make_controller(switching_topology())
        edge = planner.edges[0]
        matrix, bias = edge.matrix.copy(), edge.bias.copy()
        point = make_snapshot({"a": (0, 0), "b": (2, 3)})
        first, inactive, restored = [planner.step(point, .5) for _ in range(3)]
        self.assertEqual(first.commands, restored.commands)
        self.assertEqual(inactive.commands["a"].vx, 0)
        self.assertEqual(inactive.commands["b"].vx, 0)
        self.assertEqual(inactive.subspace_samples[0].invalid_reason, "inactive_topology")
        self.assertFalse(inactive.subspace_samples[0].active)
        self.assertIsNone(inactive.subspace_samples[0].residual)
        self.assertIsNone(inactive.subspace_samples[0].error)
        self.assertIsNone(inactive.subspace_edge_rms)
        self.assertEqual(inactive.subspace_valid_edges, 0)
        self.assertIs(planner.edges[0], edge)
        np.testing.assert_array_equal(edge.matrix, matrix)
        np.testing.assert_array_equal(edge.bias, bias)
        planner.reset()
        result = planner.step(point, .5)
        self.assertEqual(result.commands, first.commands)
        self.assertEqual(result.subspace_control_time_s, 0)
        self.assertEqual(result.subspace_topology_stage, 0)

    def test_only_enabled_neighbors_contribute_and_enter_rms(self):
        topology = SubspaceTopologyConfig(
            edges=(
                SubspaceEdgeConfig("a", "b", ((1, 0), (0, 0))),
                SubspaceEdgeConfig("a", "c", ((1, 0), (0, 0))),
            ),
            stages=(SubspaceTopologyStageConfig(0, (("b", "a"),)),),
        )
        result = make_controller(topology, ids=("a", "b", "c")).step(
            make_snapshot({"a": (0, 0), "b": (2, 0), "c": (10, 0)}), .02,
        )
        self.assertEqual(result.commands["a"].vx, 2)
        self.assertEqual(result.commands["c"].vx, 0)
        self.assertEqual(result.subspace_edge_rms, 1)
        self.assertEqual(result.subspace_valid_edges, 1)

    def test_empty_graph_preserves_time_tasks_and_speed_limit(self):
        topology = replace(switching_topology(), stages=(SubspaceTopologyStageConfig(0, ()),))
        control = SubspaceControlConfig(
            modes=(((1, 0), (1, 0)),), coefficients=lambda t: (.2 + t,),
        )
        planner = make_controller(topology, control)
        point = make_snapshot({"a": (0, 0), "b": (2, 3)})
        self.assertAlmostEqual(planner.step(point, .5).commands["a"].vx, .2)
        self.assertAlmostEqual(planner.step(point, .5).commands["b"].vx, .7)
        limited = SubspaceFormationController(("a", "b"), topology, control, "planar_xy", .1)
        self.assertAlmostEqual(limited.step(point, .5).commands["a"].vx, .1)
        empty = make_controller(SubspaceTopologyConfig()).step(point, .02)
        self.assertEqual(empty.subspace_samples, [])
        self.assertEqual(empty.commands["a"].vx, 0)

    def test_skipped_boundaries_and_invalid_state_keep_existing_clock_rules(self):
        planner = make_controller(switching_topology())
        point = make_snapshot({"a": (0, 0), "b": (2, 3)})
        planner.step(point, 10)
        self.assertEqual(planner.step(point, .02).subspace_topology_stage, 2)
        before = planner._elapsed_s
        missing = planner.step(MocapSnapshot(0), 10)
        self.assertEqual(planner._elapsed_s, before)
        self.assertFalse(missing.ready)
        self.assertEqual(missing.commands["a"].vx, 0)

    def test_spatial_feedback_and_invalid_metrics(self):
        topology = SubspaceTopologyConfig(
            edges=(SubspaceEdgeConfig("a", "b", np.eye(3), (0, 0, 1)),),
            stages=(SubspaceTopologyStageConfig(0, (("a", "b"),)),
                    SubspaceTopologyStageConfig(1, ())),
        )
        planner = make_controller(topology, space="spatial_xyz")
        point = make_snapshot({"a": (0, 0, 0), "b": (0, 0, 0)})
        first = planner.step(point, 1)
        self.assertEqual(first.commands["a"].vz, -1)
        self.assertEqual(first.subspace_samples[0].invalid_reason, "zero_relative_length")
        self.assertEqual(planner.step(point, 1).commands["a"].vz, 0)

    def test_mocap_outage_freezes_schedule_in_control_loop(self):
        class Clock:
            time = 0.0

            def monotonic(self):
                return self.time

            def sleep(self, duration):
                self.time += duration

        class Source:
            valid = True

            def get_snapshot(self):
                return make_snapshot({"a": (0, 0), "b": (2, 3)})

            def all_valid(self):
                return self.valid

        class Actuator:
            def execute(self, command, state, dt):
                return ActuationResult(command.vehicle_id, "ground_vehicle", {}, True)

            def stop(self):
                pass

        class Telemetry:
            def emit(self, frame):
                pass

        clock, source = Clock(), Source()
        planner = make_controller(switching_topology())
        loop = ControlLoop(10, True, source, planner, {name: Actuator() for name in ("a", "b")},
                           Telemetry(), lambda: False, clock=clock, control_space="planar_xy")
        self.assertEqual(loop.run_cycle().planner.subspace_control_time_s, 0)
        source.valid = False
        clock.time += 20
        self.assertIsNone(loop.run_cycle())
        source.valid = True
        result = loop.run_cycle().planner
        self.assertAlmostEqual(result.subspace_control_time_s, .1)
        self.assertEqual(result.subspace_topology_stage, 0)


class FourPeerSwitchConfigTest(unittest.TestCase):
    def test_loader_projection_and_connected_phases(self):
        self.assertIs(_load_config("switch_subspace_four_line"), CONFIG)
        CONFIG.validate()
        self.assertEqual(CONFIG.vehicle_ids, ("car1", "car5", "car6", "car8"))
        _, edges, modes = prepare_subspace(
            CONFIG.vehicle_ids, CONFIG.topology, CONFIG.subspace_control, CONFIG.control_space,
        )
        self.assertEqual(modes.shape, (8, 0))
        for edge in edges:
            np.testing.assert_allclose(edge.matrix, ((.8, .4), (.4, .2)), atol=1e-14)
            np.testing.assert_allclose(edge.matrix @ [1, -2], 0, atol=1e-14)
            np.testing.assert_array_equal(edge.bias, [0, 0])
        for stage in CONFIG.topology.stages:
            visited = {CONFIG.vehicle_ids[0]}
            while True:
                expanded = visited | {name for pair in stage.active_edges if visited.intersection(pair)
                                      for name in pair}
                if expanded == visited:
                    break
                visited = expanded
            self.assertEqual(visited, set(CONFIG.vehicle_ids))

    def test_kinematic_convergence_across_two_complete_switching_periods(self):
        direction, normal = np.array([1., -2.]) / np.sqrt(5), np.array([2., 1.]) / np.sqrt(5)
        positions = (np.outer([-.6, -.2, .2, .6], direction)
                     + np.outer([.04, -.03, .01, -.02], normal) + [.2, .3])
        initial = positions.copy()
        planner = build_swarm_planner(CONFIG)
        original_weights = [edge.matrix.copy() for edge in planner.edges]
        stages = set()
        for _ in range(1500):
            result = planner.step(make_snapshot(dict(zip(CONFIG.vehicle_ids, positions))), .02)
            stages.add(result.subspace_topology_stage)
            velocities = np.array([[result.commands[name].vx, result.commands[name].vy]
                                   for name in CONFIG.vehicle_ids])
            self.assertLess(np.max(np.linalg.norm(velocities, axis=1)), .3)
            positions += .02 * velocities
        self.assertEqual(stages, {0, 1, 2})
        np.testing.assert_allclose(positions @ normal, np.mean(initial @ normal), atol=1e-8)
        np.testing.assert_allclose(positions @ direction, initial @ direction, atol=1e-12)
        np.testing.assert_allclose(positions.mean(axis=0), initial.mean(axis=0), atol=1e-12)
        for edge, matrix in zip(planner.edges, original_weights):
            np.testing.assert_array_equal(edge.matrix, matrix)


if __name__ == "__main__":
    unittest.main()
