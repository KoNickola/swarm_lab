"""Role overrides build validated memory copies without replacing Python references."""

from pathlib import Path
import unittest

from swarm.web_bridge.configuration import configure, plain


class WebRoleConfigurationTests(unittest.TestCase):
    def test_new_leader_is_accepted_without_changing_module_or_file(self):
        path = Path(__file__).resolve().parents[1] / "configs" / "bearing_three.py"
        before = path.read_bytes()
        base = configure("bearing_three")
        for algorithm in ("bearing", "bearing_projection"):
            with self.subTest(algorithm=algorithm):
                value = plain(base)
                value["algorithm"] = algorithm
                value["vehicles"][1]["role"] = "leader"
                value["topology"]["leader_mask"][1] = True
                value["leader_target_velocities"]["car6"] = [0, 0, 0]
                restored = configure("bearing_three", value)
                self.assertTrue(restored.topology.leader_mask[1])
                self.assertEqual(tuple(restored.leader_target_velocities["car6"]), (0, 0, 0))
                self.assertEqual(restored.vehicles[1].role, "leader")
        self.assertEqual(plain(configure("bearing_three")), plain(base))
        self.assertEqual(path.read_bytes(), before)

    def test_demoted_leader_reference_is_retained_but_mask_disables_leadership(self):
        base = configure("bearing_leader_motion")
        value = plain(base)
        value["topology"]["leader_mask"] = [False]
        value["vehicles"][0]["role"] = "follower"
        restored = configure("bearing_leader_motion", value)
        vehicle_id = base.vehicle_ids[0]
        self.assertIs(restored.leader_target_velocities[vehicle_id],
                      base.leader_target_velocities[vehicle_id])
        self.assertFalse(restored.topology.leader_mask[0])

    def test_new_reference_requires_known_vehicle_and_three_finite_numbers(self):
        bad = [None, [0, 0], [0, 0, True], [0, 0, "0"], [0, 0, float("inf")],
               {"function": {"$callable": "os.system"}}]
        for target in bad:
            with self.subTest(target=target), self.assertRaises((ValueError, TypeError)):
                configure("bearing_three", {"leader_target_velocities": {
                    "car3": [0, 0, 0], "car6": target}})
        with self.assertRaises(ValueError):
            configure("bearing_three", {"leader_target_velocities": {
                "car3": [0, 0, 0], "unknown": [0, 0, 0]}})

    def test_existing_callable_reference_cannot_be_replaced(self):
        base = configure("bearing_leader_motion")
        value = plain(base)
        value["leader_target_velocities"][base.vehicle_ids[0]]["function"] = {
            "$callable": "os.system"}
        with self.assertRaises(ValueError):
            configure("bearing_leader_motion", value)

    def test_missing_leader_reference_is_still_rejected(self):
        with self.assertRaises(ValueError):
            configure("bearing_three", {"topology": {"leader_mask": [True, True, False]}})


if __name__ == "__main__":
    unittest.main()
