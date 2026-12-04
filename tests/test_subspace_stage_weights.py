"""Stage weights contain a common row space and propagate into telemetry and plots."""

import csv
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from configs.switch_subspace_six_line import CONFIG
from swarm.algorithms.subspace import SubspaceFormationController
from swarm.application.planner_factory import build_swarm_planner
from swarm.domain.config import (
    SubspaceControlConfig, SubspaceEdgeConfig, SubspaceTopologyConfig,
    SubspaceTopologyStageConfig,
)
from swarm.domain.models import ActuationResult, ControlFrame, MocapSnapshot, VehicleState
from swarm.infrastructure.telemetry.recorder import ExperimentRecorder
from tools import plot_constraint_animation as animation
from tools import plot_constraint_animation_obstacle as obstacle_animation
from tools.plot_trajectory import _read_switch_times
from tools.topology_playback import TopologyPlayback


PROJECTION = ((.8, .4), (.4, .2))
IDENTITY = ((1, 0), (0, 1))
COMMON = ((2,), (1,))


def snapshot(points):
    return MocapSnapshot(0, {
        name: VehicleState(name, x=point[0], y=point[1],
                           z=point[2] if len(point) > 2 else 0, valid=True)
        for name, point in points.items()
    })


def topology():
    return SubspaceTopologyConfig(
        edges=(SubspaceEdgeConfig("a", "b", PROJECTION, (.5, 0)),),
        stages=(
            SubspaceTopologyStageConfig(0, (("a", "b"),)),
            SubspaceTopologyStageConfig(.5, (("a", "b"),),
                                       (SubspaceEdgeConfig("b", "a", IDENTITY),)),
            SubspaceTopologyStageConfig(1, (("a", "b"),),
                                       (SubspaceEdgeConfig("a", "b", ((1.6, .8), (.8, .4))),)),
            SubspaceTopologyStageConfig(1.5, (("a", "b"),)),
        ),
        repeat_period_s=2,
        common_row_basis=COMMON,
    )


def controller(config, control=None, ids=("a", "b"), space="planar_xy"):
    return SubspaceFormationController(ids, config, control or SubspaceControlConfig(), space, 100)


class StageWeightValidationTest(unittest.TestCase):
    def test_row_containment_does_not_require_common_vectors_to_be_eigenvectors(self):
        dense = ((2, 1), (1, 3))
        for common in (COMMON, ((1, 0), (0, 1))):
            config = replace(
                topology(),
                edges=(SubspaceEdgeConfig("a", "b", dense),),
                stages=(SubspaceTopologyStageConfig(
                    0, (("a", "b"),), (SubspaceEdgeConfig("a", "b", IDENTITY),),
                ),),
                common_row_basis=common,
            )
            with self.subTest(common=common):
                planner = controller(config)
                np.testing.assert_array_equal(planner.edges[0].matrix, dense)
                np.testing.assert_array_equal(planner.stage_edges[0][0].matrix, IDENTITY)
        # The projection's kernel cannot serve as its common row subspace.
        with self.assertRaisesRegex(ValueError, "row space must contain"):
            controller(replace(topology(), common_row_basis=((1,), (-2,))))

    def test_invalid_weights_common_bases_and_override_references_are_rejected(self):
        base = topology()
        invalid = [replace(base, common_row_basis=value) for value in (
            None, ((1,),), ((), ()), ((1, 2), (-2, -4)), ((float("nan"),), (-2,)),
        )]
        for matrix in (np.zeros((2, 2)), ((0, 0), (0, 1)), ((0, 1), (0, 0)),
                       ((-.8, -.4), (-.4, -.2)), np.eye(3), ((float("nan"), 0), (0, 0))):
            invalid.append(replace(base, stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "b", matrix),),
            ),)))
        invalid.extend([
            replace(base, edges=(SubspaceEdgeConfig("a", "b", np.zeros((2, 2))),)),
            replace(base, stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "unknown", IDENTITY),),
            ),)),
            replace(base, stages=(SubspaceTopologyStageConfig(
                0, (), (SubspaceEdgeConfig("a", "b", IDENTITY),),
            ),)),
            replace(base, stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "b", IDENTITY), SubspaceEdgeConfig("b", "a", IDENTITY)),
            ),)),
            replace(base, stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "b", IDENTITY, (0, 0)),),
            ),)),
            replace(base, stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "b"),),
            ),)),
        ])
        for invalid_topology in invalid:
            with self.subTest(topology=invalid_topology), self.assertRaises(ValueError):
                controller(invalid_topology)

    def test_stage_feasibility_and_task_mode_checks_include_new_constraints(self):
        base_matrix, constrain_y = np.diag([0, 0, 1]), np.diag([0, 1, 1])
        common = ((0,), (0,), (1,))
        base = SubspaceTopologyConfig(
            edges=(SubspaceEdgeConfig("a", "b", base_matrix),),
            stages=(SubspaceTopologyStageConfig(
                0, (("a", "b"),), (SubspaceEdgeConfig("a", "b", constrain_y),),
            ),),
            common_row_basis=common,
        )
        control = SubspaceControlConfig(modes=(((0, 0, 0), (0, 1, 0)),), coefficients=(1,))
        with self.assertRaisesRegex(ValueError, "every stage"):
            controller(base, control, space="spatial_xyz")
        pairs = (("a", "b"), ("b", "c"), ("a", "c"))
        inconsistent = replace(
            base,
            edges=tuple(SubspaceEdgeConfig(a, b, base_matrix, (0, 1, 0)) for a, b in pairs),
            stages=(SubspaceTopologyStageConfig(
                0, pairs, tuple(SubspaceEdgeConfig(a, b, constrain_y) for a, b in pairs),
            ),),
        )
        with self.assertRaisesRegex(ValueError, "stage biases"):
            controller(inconsistent, ids=("a", "b", "c"), space="spatial_xyz")

    def test_six_car_second_and_fourth_stages_use_full_rank_identity_overrides(self):
        CONFIG.validate()
        planner = build_swarm_planner(CONFIG)
        counts = []
        for edges, mask in zip(planner.stage_edges, planner.topology_schedule.masks):
            counts.append(sum(active and np.linalg.matrix_rank(edge.matrix) == 2
                              for edge, active in zip(edges, mask)))
            for edge in edges:
                coefficients, *_ = np.linalg.lstsq(edge.matrix.T, [1, -2], rcond=None)
                np.testing.assert_allclose(edge.matrix.T @ coefficients, [1, -2], atol=1e-14)
        self.assertEqual(counts, [0, 2, 0, 2, 0])


class StageWeightRuntimeTest(unittest.TestCase):
    def test_raw_feedback_point_constraint_restoration_wrap_and_reset(self):
        planner = controller(topology())
        point = snapshot({"a": (0, 0), "b": (2, 3)})
        first, identity, scaled, restored, wrapped = [planner.step(point, .5) for _ in range(5)]
        self.assertAlmostEqual(first.commands["a"].vx, 2.4)
        self.assertAlmostEqual(first.commands["a"].vy, 1.2)
        self.assertEqual((identity.commands["a"].vx, identity.commands["a"].vy), (1.5, 3))
        self.assertEqual((identity.commands["b"].vx, identity.commands["b"].vy), (-1.5, -3))
        self.assertTrue(identity.subspace_samples[0].active)
        self.assertEqual(np.linalg.matrix_rank(identity.subspace_samples[0].matrix), 2)
        self.assertEqual(identity.subspace_valid_edges, 1)
        self.assertAlmostEqual(scaled.commands["a"].vx, 4.8)
        self.assertAlmostEqual(scaled.subspace_samples[0].matrix_norm, 2)
        self.assertAlmostEqual(scaled.subspace_edge_rms, first.subspace_edge_rms)
        self.assertEqual(restored.commands, first.commands)
        self.assertEqual(wrapped.commands, first.commands)
        np.testing.assert_array_equal(planner.edges[0].matrix, PROJECTION)
        np.testing.assert_array_equal(planner.edges[0].bias, [.5, 0])
        planner.reset()
        self.assertEqual(planner.step(point, .5).commands, first.commands)

    def test_spatial_plane_and_common_task_translation(self):
        config = SubspaceTopologyConfig(
            edges=(SubspaceEdgeConfig("a", "b", np.diag([0, 1, 1])),),
            stages=(SubspaceTopologyStageConfig(0, (("a", "b"),)),
                    SubspaceTopologyStageConfig(1, (("a", "b"),),
                                               (SubspaceEdgeConfig("a", "b", np.diag([0, 0, 1])),))),
            common_row_basis=((0,), (0,), (1,)),
        )
        control = SubspaceControlConfig(modes=(((1, 0, 0), (1, 0, 0)),), coefficients=(.2,))
        planner = controller(config, control, space="spatial_xyz")
        point = snapshot({"a": (0, 0, 0), "b": (1, 2, 3)})
        first, plane = [planner.step(point, 1) for _ in range(2)]
        self.assertEqual((first.commands["a"].vx, first.commands["a"].vy, first.commands["a"].vz), (.2, 2, 3))
        self.assertEqual((plane.commands["a"].vx, plane.commands["a"].vy, plane.commands["a"].vz), (.2, 0, 3))

    def test_actual_matrices_are_logged_and_matrix_only_switches_are_visualized(self):
        planner = controller(topology())
        point = snapshot({"a": (0, 0), "b": (2, 3)})
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "run"
            recorder = ExperimentRecorder(directory, {}, 100, 1)
            try:
                for index in range(4):
                    result = planner.step(point, .5)
                    recorder.emit(ControlFrame(index * .5, .5, point, result, {}))
            finally:
                recorder.close()
            events = [json.loads(line) for line in (directory / "subspace_topology.jsonl").read_text().splitlines()]
            self.assertEqual(len(events), 4)
            self.assertTrue(all(event["active_edges"] == [["a", "b"]] for event in events))
            self.assertEqual(events[1]["edge_matrices"][0]["matrix"], [[1, 0], [0, 1]])
            self.assertEqual(_read_switch_times(directory), [.5, 1, 1.5])
            playback = TopologyPlayback(directory, [SimpleNamespace(source="a", target="b")])
            self.assertEqual(len(playback.active_pairs(.5)), 1)
            self.assertEqual(len(playback.constraint_pairs(.5)), 1)
            self.assertEqual(len(playback.constraint_pairs(1)), 1)
            with (directory / "subspace_edges.csv").open() as source:
                rows = list(csv.DictReader(source))
            self.assertEqual(rows[1]["matrix_dimension"], "2")
            self.assertEqual(float(rows[1]["matrix_xx"]), 1)
            self.assertEqual(rows[1]["matrix_zz"], "")
            self.assertAlmostEqual(float(rows[2]["matrix_xx"]), 1.6)

    def test_constraint_animations_keep_identity_weight_edges_visible(self):
        planner = build_swarm_planner(CONFIG)
        angles = np.arange(6) * 2 * np.pi / 6
        point = snapshot(dict(zip(CONFIG.vehicle_ids, np.column_stack((np.cos(angles), np.sin(angles))))))
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "run"
            recorder = ExperimentRecorder(directory, {"experiment": asdict(CONFIG)}, 100, 1)
            try:
                for index in range(5):
                    result = planner.step(point, 2)
                    actuations = {name: ActuationResult(name, "ground_vehicle", {}, True)
                                  for name in CONFIG.vehicle_ids}
                    recorder.emit(ControlFrame(index / 20, 2, point, result, actuations))
            finally:
                recorder.close()
            for module in (animation, obstacle_animation):
                counts = []

                def capture(figure, update, durations_ms, output_path):
                    for index in range(len(durations_ms)):
                        update(index)
                        counts.append(sum(line.get_visible() for line in figure.axes[0].lines
                                          if line.get_zorder() == 3))

                with self.subTest(module=module.__name__), patch.object(module, "save_timed_gif", capture):
                    module.plot_constraint_animation(directory, fps=20, dpi=30)
                    self.assertEqual(counts, [6, 5, 5, 5, 15])


if __name__ == "__main__":
    unittest.main()
