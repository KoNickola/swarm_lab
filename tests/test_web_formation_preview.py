import unittest

import numpy as np

from swarm.domain.subspace import prepare_subspace, prepare_subspace_stages
from swarm.web_bridge.configuration import configure
from swarm.web_bridge.formation_preview import formation_previews


class FormationPreviewTests(unittest.TestCase):
    def test_default_bearing_preview_forms_the_configured_triangle(self):
        preview = formation_previews(configure("bearing_three"))[0]
        points = {name: np.array([point["x"], point["y"]]) for name, point in preview.items()}
        np.testing.assert_allclose(points["car6"] - points["car3"], [1, 0], atol=1e-7)
        np.testing.assert_allclose(points["car7"] - points["car3"], [0, 1], atol=1e-7)

    def test_subspace_previews_satisfy_stage_weights_and_biases(self):
        for name in ("subspace_four_square", "subspace_two_aff", "switch_subspace_six_line"):
            config = configure(name)
            dimension, edges, modes = prepare_subspace(config.vehicle_ids, config.topology,
                                                       config.subspace_control, config.control_space)
            schedule, stages = prepare_subspace_stages(config.topology, edges, modes, dimension)
            previews = formation_previews(config)
            for index, weights in enumerate(stages):
                with self.subTest(config=name, stage=index):
                    points = np.array([[previews[index][vehicle][axis] for axis in ("x", "y")]
                                       for vehicle in config.vehicle_ids])
                    self.assertGreater(np.max(np.ptp(points, axis=0)), 1e-7)
                    for edge, active in zip(weights, schedule.masks[index]):
                        if active:
                            displacement = points[edge.target] - points[edge.source] - edge.bias
                            np.testing.assert_allclose(edge.matrix @ displacement, 0, atol=1e-7)

    def test_single_vehicle_has_no_formation_geometry(self):
        self.assertIsNone(formation_previews(configure("bearing_leader_motion"))[0])
