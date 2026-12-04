"""Validate matrix-weight constraints and precompile common-subspace stages."""

from bisect import bisect_right
from dataclasses import dataclass
from math import isfinite
from typing import Optional, Tuple

import numpy as np

from swarm.domain.config import SubspaceEdgeConfig, SubspaceTopologyConfig, SubspaceTopologyStageConfig

TOLERANCE = 1e-9


def finite_array(value, name):
    """Convert numeric input without silently accepting nonfinite entries."""
    try:
        array = np.array(value, dtype=float, copy=True)
    except (TypeError, ValueError):
        raise ValueError("%s must be a rectangular numeric array" % name) from None
    if not np.all(np.isfinite(array)):
        raise ValueError("%s must contain finite values" % name)
    return array


def projection_from_free_basis(basis):
    """Return I-QQ^T for independent basis columns (shape d by q)."""
    basis = finite_array(basis, "free basis")
    if basis.ndim != 2 or basis.shape[0] not in (2, 3):
        raise ValueError("free basis must have two or three rows")
    if np.linalg.matrix_rank(basis, tol=TOLERANCE) != basis.shape[1]:
        raise ValueError("free basis columns must be linearly independent")
    q, _ = np.linalg.qr(basis, mode="reduced")
    matrix = np.eye(basis.shape[0]) - q @ q.T
    return tuple(tuple(float(x) for x in row) for row in matrix)


def matrix_from_expected_points(points):
    """Build the constrained projection from two expected relative points."""

    if points is None or len(points) != 2:
        raise ValueError("expected_points must contain two points")
    first = finite_array(points[0], "expected source point")
    second = finite_array(points[1], "expected target point")
    if first.ndim != 1 or second.ndim != 1 or first.shape != second.shape:
        raise ValueError("expected points must be equal-length vectors")
    direction = second - first
    if direction.size not in (2, 3) or np.linalg.norm(direction) <= TOLERANCE:
        raise ValueError("expected points must define a nonzero 2D or 3D direction")
    return np.array(projection_from_free_basis(direction.reshape(-1, 1)))


def matrix_from_free_direction(direction):
    """Build the constrained projection from one free-subspace vector."""

    vector = finite_array(direction, "free direction")
    if vector.ndim != 1 or vector.size not in (2, 3):
        raise ValueError("free direction must be a 2D or 3D vector")
    if np.linalg.norm(vector) <= TOLERANCE:
        raise ValueError("free direction must be nonzero")
    return np.array(projection_from_free_basis(vector.reshape(-1, 1)))


def task_coefficients(value, count):
    coefficients = finite_array(value, "task coefficients")
    if coefficients.shape != (count,):
        raise ValueError("task coefficients must match mode count")
    return coefficients


def evaluate_task_coefficients(value, count, time_s):
    """Evaluate one vector function or one independent function per mode."""

    if callable(value):
        evaluated = value(time_s)
    else:
        if len(value) != count:
            raise ValueError("task coefficients must match mode count")
        evaluated = tuple(
            item(time_s) if callable(item) else item
            for item in value
        )
    coefficients = finite_array(evaluated, "task coefficients")
    if coefficients.shape != (count,):
        raise ValueError("task coefficients must match mode count")
    return coefficients


def prepare_modes(value, vehicle_count, dimension):
    """Normalize grouped modes or the legacy stacked matrix representation."""

    modes = finite_array(value, "task modes")
    if modes.ndim == 3:
        if modes.shape[1:] != (vehicle_count, dimension):
            raise ValueError(
                "grouped task modes must have shape "
                "(mode_count, vehicle_count, dimension)"
            )
        # Grouped input is easier to edit: modes[mode][vehicle][axis].
        return modes.transpose(1, 2, 0).reshape(vehicle_count * dimension, modes.shape[0])
    if modes.ndim == 2 and modes.shape[0] == vehicle_count * dimension:
        return modes
    raise ValueError(
        "task modes must be grouped by mode or have "
        "vehicle_count * dimension rows"
    )


@dataclass(frozen=True)
class PreparedEdge:
    source: int
    target: int
    matrix: np.ndarray
    bias: np.ndarray
    matrix_norm: float


def prepare_edge_matrix(edge, dimension):
    """Construct a finite symmetric PSD weight in the configured control space."""
    if edge.matrix is not None:
        matrix = finite_array(edge.matrix, "edge matrix")
    elif edge.free_direction is not None:
        matrix = matrix_from_free_direction(edge.free_direction)
    elif edge.expected_points is not None:
        matrix = matrix_from_expected_points(edge.expected_points)
    else:
        raise ValueError("subspace edge requires matrix, free_direction, or expected_points")
    if matrix.shape != (dimension, dimension):
        raise ValueError("edge matrix/bias dimensions must match control space")
    if not np.allclose(matrix, matrix.T, atol=TOLERANCE, rtol=0):
        raise ValueError("edge matrix must be symmetric")
    if np.min(np.linalg.eigvalsh(matrix)) < -TOLERANCE:
        raise ValueError("edge matrix must be positive semidefinite")
    return matrix


def prepare_common_row_basis(value, dimension):
    """Normalize independent basis columns for common row-space checks."""
    if value is None:
        return np.zeros((dimension, 0))
    basis = finite_array(value, "common row basis")
    if (basis.ndim != 2 or basis.shape[0] != dimension
            or not 1 <= basis.shape[1] <= dimension):
        raise ValueError("common row basis must have dimension rows and nonempty basis columns")
    if np.linalg.matrix_rank(basis, tol=TOLERANCE) != basis.shape[1]:
        raise ValueError("common row basis columns must be linearly independent")
    return np.linalg.qr(basis, mode="reduced")[0]


def validate_common_row_space(matrix, common, name):
    """Check containment using an orthonormal basis for the numerical row space."""
    _, singular_values, vectors = np.linalg.svd(matrix, full_matrices=False)
    rows = vectors[singular_values > TOLERANCE]
    if not np.allclose(rows.T @ (rows @ common), common, atol=TOLERANCE, rtol=0):
        raise ValueError("%s row space must contain the common row subspace" % name)


@dataclass(frozen=True)
class PreparedTopologySchedule:
    """Precompiled activation masks; candidate edge order remains fixed."""

    starts: Tuple[float, ...]
    masks: Tuple[Tuple[bool, ...], ...]
    repeat_period_s: Optional[float] = None

    def select(self, time_s):
        """Return the stage and mask at the beginning of a control step."""
        if not self.starts:
            return None, self.masks[0]
        phase_time = (time_s if self.repeat_period_s is None
                      else time_s % self.repeat_period_s)
        index = bisect_right(self.starts, phase_time) - 1
        return index, self.masks[index]


def prepare_topology_schedule(topology):
    """Validate switch boundaries and resolve undirected pairs once."""
    pairs = {
        frozenset((edge.source_id, edge.target_id)): index
        for index, edge in enumerate(topology.edges)
    }
    if not topology.stages:
        if topology.repeat_period_s is not None:
            raise ValueError("topology repeat period requires stages")
        return PreparedTopologySchedule((), ((True,) * len(topology.edges),))
    starts, masks = [], []
    for stage in topology.stages:
        if not isinstance(stage, SubspaceTopologyStageConfig):
            raise ValueError("topology stages require SubspaceTopologyStageConfig")
        if not isinstance(stage.start_s, (int, float)) or not isfinite(stage.start_s) or stage.start_s < 0:
            raise ValueError("topology stage start_s must be nonnegative and finite")
        if not starts and stage.start_s != 0:
            raise ValueError("topology stages must start at zero")
        if starts and stage.start_s <= starts[-1]:
            raise ValueError("topology stage times must be strictly increasing")
        if not isinstance(stage.active_edges, (tuple, list)):
            raise ValueError("active_edges must be a sequence of vehicle ID pairs")
        active, mask = set(), [False] * len(topology.edges)
        for pair in stage.active_edges:
            if (not isinstance(pair, (tuple, list)) or len(pair) != 2
                    or not all(isinstance(name, str) for name in pair)):
                raise ValueError("active edge must contain two vehicle IDs")
            if pair[0] == pair[1]:
                raise ValueError("topology stage self edges are not allowed")
            key = frozenset(pair)
            if key not in pairs:
                raise ValueError("topology stage references unknown candidate edge")
            if key in active:
                raise ValueError("duplicate undirected edge in topology stage")
            active.add(key)
            mask[pairs[key]] = True
        if not isinstance(stage.edge_overrides, (tuple, list)):
            raise ValueError("edge_overrides must be a sequence of SubspaceEdgeConfig")
        overridden = set()
        for override in stage.edge_overrides:
            if not isinstance(override, SubspaceEdgeConfig):
                raise ValueError("stage edge overrides require SubspaceEdgeConfig")
            key = frozenset((override.source_id, override.target_id))
            if key not in pairs:
                raise ValueError("stage weight references unknown candidate edge")
            if key not in active:
                raise ValueError("stage weight overrides must reference active edges")
            if key in overridden:
                raise ValueError("duplicate undirected stage weight override")
            if override.bias is not None:
                raise ValueError("stage weight overrides cannot change edge bias")
            overridden.add(key)
        starts.append(float(stage.start_s))
        masks.append(tuple(mask))
    period = topology.repeat_period_s
    if period is not None and (
        not isinstance(period, (int, float)) or not isfinite(period) or period <= starts[-1]
    ):
        raise ValueError("topology repeat period must be finite and exceed the last stage start")
    if any(stage.edge_overrides for stage in topology.stages) and topology.common_row_basis is None:
        raise ValueError("stage weight overrides require common_row_basis")
    return PreparedTopologySchedule(tuple(starts), tuple(masks), period)


def prepare_subspace_stages(topology, edges, modes, dimension):
    """Prepare independent stage weights and validate their common constraints."""
    schedule = prepare_topology_schedule(topology)
    common = prepare_common_row_basis(topology.common_row_basis, dimension)
    for edge in edges:
        validate_common_row_space(edge.matrix, common, "edge matrix")
    base_edges = tuple(edges)
    if not topology.stages:
        return schedule, (base_edges,)
    pairs = {frozenset((edge.source_id, edge.target_id)): index
             for index, edge in enumerate(topology.edges)}
    prepared = []
    for stage, mask in zip(topology.stages, schedule.masks):
        stage_edges = list(base_edges)
        for override in stage.edge_overrides:
            index = pairs[frozenset((override.source_id, override.target_id))]
            edge = base_edges[index]
            matrix = prepare_edge_matrix(override, dimension)
            validate_common_row_space(matrix, common, "stage matrix")
            stage_edges[index] = PreparedEdge(
                edge.source, edge.target, matrix, edge.bias, float(np.linalg.norm(matrix, 2)),
            )
        if stage.edge_overrides:
            rows, offsets = [], []
            for edge, active in zip(stage_edges, mask):
                if not active:
                    continue
                row = np.zeros((dimension, modes.shape[0]))
                row[:, edge.source*dimension:(edge.source+1)*dimension] = -edge.matrix
                row[:, edge.target*dimension:(edge.target+1)*dimension] = edge.matrix
                rows.append(row)
                offsets.append(edge.matrix @ edge.bias)
            constraints, rhs = np.vstack(rows), np.concatenate(offsets)
            feasible, *_ = np.linalg.lstsq(constraints, rhs, rcond=TOLERANCE)
            if not np.allclose(constraints @ feasible, rhs, atol=TOLERANCE, rtol=0):
                raise ValueError("subspace stage biases are not jointly feasible")
            if not np.allclose(constraints @ modes, 0, atol=TOLERANCE, rtol=0):
                raise ValueError("task modes must lie in every stage constraint nullspace")
        prepared.append(tuple(stage_edges))
    return schedule, tuple(prepared)


def prepare_subspace(vehicle_ids, topology, control, control_space):
    """Check edge feasibility and task modes before resources are connected."""
    if not isinstance(topology, SubspaceTopologyConfig):
        raise ValueError("subspace requires SubspaceTopologyConfig")
    if control_space not in ("planar_xy", "spatial_xyz"):
        raise ValueError("unsupported control_space")
    d = 2 if control_space == "planar_xy" else 3
    n = len(vehicle_ids)
    if not n or len(set(vehicle_ids)) != n:
        raise ValueError("vehicle IDs must be nonempty and unique")
    if not np.isfinite(control.k) or control.k <= 0:
        raise ValueError("subspace k must be positive and finite")
    indices = {name: i for i, name in enumerate(vehicle_ids)}
    seen, edges, rows, offsets = set(), [], [], []
    for edge in topology.edges:
        if edge.source_id not in indices or edge.target_id not in indices:
            raise ValueError("subspace edge references unknown vehicle")
        i, j = indices[edge.source_id], indices[edge.target_id]
        if i == j:
            raise ValueError("subspace self edges are not allowed")
        pair = tuple(sorted((i, j)))
        if pair in seen:
            raise ValueError("duplicate undirected subspace edge")
        seen.add(pair)
        matrix = prepare_edge_matrix(edge, d)
        bias = np.zeros(d) if edge.bias is None else finite_array(edge.bias, "edge bias")
        if matrix.shape != (d, d) or bias.shape != (d,):
            raise ValueError("edge matrix/bias dimensions must match control space")
        edges.append(PreparedEdge(i, j, matrix, bias, float(np.linalg.norm(matrix, 2))))
        row = np.zeros((d, n * d))
        row[:, i*d:(i+1)*d] = -matrix
        row[:, j*d:(j+1)*d] = matrix
        rows.append(row)
        offsets.append(matrix @ bias)
    constraints = np.vstack(rows) if rows else np.zeros((0, n*d))
    rhs = np.concatenate(offsets) if offsets else np.zeros(0)
    if rows:
        feasible, *_ = np.linalg.lstsq(constraints, rhs, rcond=TOLERANCE)
        if not np.allclose(constraints @ feasible, rhs, atol=TOLERANCE, rtol=0):
            raise ValueError("subspace biases are not jointly feasible")
    modes = (np.zeros((n*d, 0)) if control.modes is None
             else prepare_modes(control.modes, n, d))
    # For symmetric PSD weights, edgewise nullspace equals null(L_A).
    if not np.allclose(constraints @ modes, 0, atol=TOLERANCE, rtol=0):
        raise ValueError("task modes must lie in the constraint nullspace")
    if control.task_feedback is not None:
        from swarm.domain.tasks import validate_task_feedback

        if callable(control.coefficients) or len(control.coefficients):
            raise ValueError("task_feedback and time coefficients are mutually exclusive")
        validate_task_feedback(control.task_feedback, vehicle_ids, d, modes.shape[1])
    elif callable(control.coefficients):
        if modes.shape[1] == 0:
            raise ValueError("task coefficient function requires modes")
    else:
        if len(control.coefficients) != modes.shape[1]:
            raise ValueError("task coefficients must match mode count")
        for coefficient in control.coefficients:
            if not callable(coefficient):
                task_coefficients((coefficient,), 1)
    prepare_subspace_stages(topology, edges, modes, d)
    return d, tuple(edges), modes
