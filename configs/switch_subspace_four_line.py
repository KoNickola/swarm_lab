"""Four peers align relative positions with span{(1, -2)} under switching graphs.

Each phase is connected. The fixed edge weights constrain normal separation;
position along the line and the common world-frame offset remain free.
"""

from swarm.domain.config import (
    ExperimentConfig,
    SubspaceControlConfig,
    SubspaceEdgeConfig,
    SubspaceTopologyConfig,
    SubspaceTopologyStageConfig,
    VehicleConfig,
)


FREE_DIRECTION = (1.0, -2.0)
FEEDBACK_GAIN = 1.0
PHASE_DURATION_S = 2.0
REPEAT_PERIOD_S = 3.0 * PHASE_DURATION_S

# Candidate weights are constructed once, including edges inactive at t=0.
CANDIDATE_EDGES = (
    ("car1", "car5"),
    ("car1", "car6"),
    ("car1", "car8"),
    ("car5", "car6"),
    ("car5", "car8"),
    ("car6", "car8"),
)

# Sketch labels are car numbers; layouts show connectivity, not target positions.
# Vector overview: figures/switch_subspace_four_line.svg.
# Ring (4 edges):
#   1 ----- 5
#   |       |
#   8 ----- 6
RING_EDGES = (
    ("car1", "car5"), ("car5", "car6"),
    ("car6", "car8"), ("car8", "car1"),
)

# Star (3 edges):
#        5
#        |
#   6 -- 1 -- 8
STAR_EDGES = (("car1", "car5"), ("car1", "car6"), ("car1", "car8"))

# Path (3 edges):
#   1 --- 6 --- 5 --- 8
PATH_EDGES = (("car1", "car6"), ("car6", "car5"), ("car5", "car8"))


CONFIG = ExperimentConfig(
    name="switch_subspace_four_line",
    algorithm="subspace",
    control_space="planar_xy",
    vehicles=(
        VehicleConfig("car1", "peer", "ground_vehicle", "10.1.1.81"),
        VehicleConfig("car5", "peer", "ground_vehicle", "10.1.1.85"),
        VehicleConfig("car6", "peer", "ground_vehicle", "10.1.1.86"),
        VehicleConfig("car8", "peer", "ground_vehicle", "10.1.1.88"),
    ),
    topology=SubspaceTopologyConfig(
        edges=tuple(
            SubspaceEdgeConfig(source, target, free_direction=FREE_DIRECTION)
            for source, target in CANDIDATE_EDGES
        ),
        stages=(
            SubspaceTopologyStageConfig(0.0, RING_EDGES),
            SubspaceTopologyStageConfig(PHASE_DURATION_S, STAR_EDGES),
            SubspaceTopologyStageConfig(2.0 * PHASE_DURATION_S, PATH_EDGES),
        ),
        repeat_period_s=REPEAT_PERIOD_S,
    ),
    leader_target_velocities={},
    subspace_control=SubspaceControlConfig(k=FEEDBACK_GAIN),
)
