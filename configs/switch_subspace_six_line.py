"""Six peers share common row subspace span{(1, -2)} across five topologies.

Four switches occur at 2, 4, 6, and 8 seconds of effective control time.
The final complete graph remains active without cycling.
Base edge kernels are span{(2, 1)}. Stages two and four use identity weights
on selected edges, reducing their kernels to {0}.
"""

from itertools import combinations

from swarm.domain.config import (
    ExperimentConfig,
    SubspaceControlConfig,
    SubspaceEdgeConfig,
    SubspaceTopologyConfig,
    SubspaceTopologyStageConfig,
    VehicleConfig,
)


VEHICLE_NUMBERS = (1, 2, 3, 5, 6, 8)
VEHICLE_IDS = tuple("car%d" % number for number in VEHICLE_NUMBERS)
FREE_DIRECTION = (2.0, 1.0)
COMMON_ROW_BASIS = ((1.0,), (-2.0,))
POINT_MATRIX = ((1.0, 0.0), (0.0, 1.0))
FEEDBACK_GAIN = 1.0
PHASE_DURATION_S = 1.8

# Sketch labels are car numbers; layouts show connectivity, not target positions.
# Vector overview: figures/switch_subspace_six_line.svg.
# Ring (6 edges):
#       1 ----- 2
#      /         \
#     8           3
#      \         /
#       6 ----- 5
RING_EDGES = (
    ("car1", "car2"), ("car2", "car3"), ("car3", "car5"),
    ("car5", "car6"), ("car6", "car8"), ("car8", "car1"),
)

# Star (5 enabled edges); dotted links have A=I and kernel {0}.
#        2
#        |
#   3 -- 1 .. 5
#       / :
#      6   8
STAR_EDGES = (
    ("car1", "car2"), ("car1", "car3"), ("car1", "car5"),
    ("car1", "car6"), ("car1", "car8"),
)
# Identity weights constrain both components of relative displacement in stage two.
STAR_EDGE_OVERRIDES = (
    SubspaceEdgeConfig("car1", "car5", matrix=POINT_MATRIX),
    SubspaceEdgeConfig("car1", "car8", matrix=POINT_MATRIX),
)

# Path (5 edges):
#   1 --- 3 --- 6 --- 2 --- 8 --- 5
PATH_EDGES = (
    ("car1", "car3"), ("car3", "car6"), ("car6", "car2"),
    ("car2", "car8"), ("car8", "car5"),
)

# Double star (5 enabled edges); dotted links have A=I and kernel {0}.
#   2       5
#   :       |
#   1 ----- 6
#   |       :
#   3       8
DOUBLE_STAR_EDGES = (
    ("car1", "car6"), ("car1", "car2"), ("car1", "car3"),
    ("car6", "car5"), ("car6", "car8"),
)
# Identity weights constrain both components of relative displacement in stage four.
DOUBLE_STAR_EDGE_OVERRIDES = (
    SubspaceEdgeConfig("car1", "car2", matrix=POINT_MATRIX),
    SubspaceEdgeConfig("car6", "car8", matrix=POINT_MATRIX),
)

# Complete K6 (15 edges): every pair is connected; adjacency sketch below.
#       1 2 3 5 6 8
#   1   - 1 1 1 1 1
#   2   1 - 1 1 1 1
#   3   1 1 - 1 1 1
#   5   1 1 1 - 1 1
#   6   1 1 1 1 - 1
#   8   1 1 1 1 1 -
COMPLETE_EDGES = tuple(combinations(VEHICLE_IDS, 2))

# Base weights and all stage overrides are prepared before the first control step.
CANDIDATE_EDGES = COMPLETE_EDGES


CONFIG = ExperimentConfig(
    name="switch_subspace_six_line",
    algorithm="subspace",
    control_space="planar_xy",
    vehicles=tuple(
        VehicleConfig(
            "car%d" % number, "peer", "ground_vehicle", "10.1.1.%d" % (80 + number),
        )
        for number in VEHICLE_NUMBERS
    ),
    topology=SubspaceTopologyConfig(
        edges=tuple(
            SubspaceEdgeConfig(source, target, free_direction=FREE_DIRECTION)
            for source, target in CANDIDATE_EDGES
        ),
        stages=(
            SubspaceTopologyStageConfig(0.0, RING_EDGES),
            SubspaceTopologyStageConfig(
                PHASE_DURATION_S, STAR_EDGES, edge_overrides=STAR_EDGE_OVERRIDES,
            ),
            SubspaceTopologyStageConfig(1.5 * PHASE_DURATION_S, PATH_EDGES),
            SubspaceTopologyStageConfig(
                2.5 * PHASE_DURATION_S, DOUBLE_STAR_EDGES,
                edge_overrides=DOUBLE_STAR_EDGE_OVERRIDES,
            ),
            SubspaceTopologyStageConfig(3 * PHASE_DURATION_S, COMPLETE_EDGES),
        ),
        repeat_period_s=None,
        common_row_basis=COMMON_ROW_BASIS,
    ),
    leader_target_velocities={},
    subspace_control=SubspaceControlConfig(k=FEEDBACK_GAIN),
)
