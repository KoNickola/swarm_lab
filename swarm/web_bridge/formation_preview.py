"""Build a display-only representative of the applied planar constraints."""

import numpy as np

from swarm.domain.subspace import TOLERANCE, prepare_subspace, prepare_subspace_stages


def _difference(count, source, target):
    row = np.zeros((2, count * 2))
    row[:, source * 2:source * 2 + 2] = -np.eye(2)
    row[:, target * 2:target * 2 + 2] = np.eye(2)
    return row


def _fit(rows, values, seed):
    matrix = np.vstack(rows)
    rhs = np.concatenate(values)
    # Keep the seed's unconstrained degrees of freedom for a readable illustration.
    correction, *_ = np.linalg.lstsq(matrix, rhs - matrix @ seed, rcond=TOLERANCE)
    points = seed + correction
    return points if np.allclose(matrix @ points, rhs, atol=1e-7, rtol=0) else None


def formation_preview(config, stage, prepared=None):
    """Return reference XY points, or None when the geometry cannot be shown."""
    ids = config.vehicle_ids
    count = len(ids)
    if count < 2 or config.control_space != "planar_xy":
        return None
    rows, values = [], []
    if config.algorithm == "subspace":
        if prepared is None:
            d, edges, modes = prepare_subspace(ids, config.topology, config.subspace_control,
                                               config.control_space)
            prepared = prepare_subspace_stages(config.topology, edges, modes, d)
        schedule, stage_edges = prepared
        index = stage if stage is not None else 0
        hints, vectors = [], []
        for edge, source, active in zip(stage_edges[index], config.topology.edges, schedule.masks[index]):
            if active and edge.matrix_norm > TOLERANCE:
                weight = edge.matrix / edge.matrix_norm
                difference = _difference(count, edge.source, edge.target)
                rows.append(weight @ difference)
                values.append(weight @ edge.bias)
                if source.free_direction is not None:
                    hints.append(difference)
                    vectors.append(edge.bias + source.free_direction)
                elif source.expected_points is not None:
                    hints.append(difference)
                    first, second = np.asarray(source.expected_points)
                    vectors.append(second - first)
        if not rows:
            return None
        angles = np.arange(count) * 2 * np.pi / count + np.pi / 7
        seed = np.column_stack((np.cos(angles), np.sin(angles))).ravel()
        if hints:
            hint_matrix = np.vstack(hints)
            correction, *_ = np.linalg.lstsq(hint_matrix, np.concatenate(vectors) - hint_matrix @ seed,
                                             rcond=TOLERANCE)
            candidate = _fit(rows, values, seed + correction)
            if candidate is not None and np.max(np.ptp(candidate.reshape(count, 2), axis=0)) > TOLERANCE:
                seed = candidate
        points = _fit(rows, values, seed)
    else:
        differences, desired_vectors = [], []
        for i, row in enumerate(config.topology.adjacency_matrix):
            for j, active in enumerate(row):
                if not active:
                    continue
                vector = np.asarray(config.topology.bearing_matrix[i][j][:2], dtype=float)
                norm = np.linalg.norm(vector)
                if norm <= TOLERANCE:
                    return None
                difference = _difference(count, i, j)
                direction = vector / norm
                differences.append(difference)
                desired_vectors.append(vector)
                rows.append(np.array([[-direction[1], direction[0]]]) @ difference)
                values.append(np.zeros(1))
        if not rows:
            return None
        reference, *_ = np.linalg.lstsq(np.vstack(differences), np.concatenate(desired_vectors),
                                        rcond=TOLERANCE)
        if config.algorithm == "bearing" and config.formation_control.bearing_mode == "bearing_based":
            points = _fit(differences, desired_vectors, reference)
        else:
            points = _fit(rows, values, reference)
        if points is not None and any(np.dot(difference @ points, vector) <= TOLERANCE
                                      for difference, vector in zip(differences, desired_vectors)):
            return None
    if points is None or not np.all(np.isfinite(points)):
        return None
    xy = points.reshape(count, 2)
    if np.max(np.ptp(xy, axis=0)) <= TOLERANCE:
        return None
    return {name: {"x": float(x), "y": float(y)} for name, (x, y) in zip(ids, xy)}


def formation_previews(config):
    """Prepare display data when applying a configuration, outside the control loop."""
    prepared = None
    stages = getattr(config.topology, "stages", ())
    try:
        if config.algorithm == "subspace" and config.control_space == "planar_xy":
            d, edges, modes = prepare_subspace(config.vehicle_ids, config.topology,
                                               config.subspace_control, config.control_space)
            prepared = prepare_subspace_stages(config.topology, edges, modes, d)
        return {stage: formation_preview(config, stage, prepared)
                for stage in range(max(1, len(stages)))}
    except (ValueError, ArithmeticError, np.linalg.LinAlgError):
        return {}
