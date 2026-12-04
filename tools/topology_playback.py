"""Resolve recorded activation events on the trajectory playback timeline."""

from bisect import bisect_right
import json
from math import isfinite


def event_edge_matrices(record):
    """Read optional actual weights while accepting legacy graph-only events."""
    if "edge_matrices" not in record:
        return None
    if not isinstance(record["edge_matrices"], list):
        raise ValueError("event edge_matrices must be a list")
    matrices = {}
    for entry in record["edge_matrices"]:
        source, target = entry["source_id"], entry["target_id"]
        if not isinstance(source, str) or not isinstance(target, str) or source == target:
            raise ValueError("event matrix requires distinct vehicle IDs")
        try:
            matrix = tuple(tuple(float(value) for value in row) for row in entry["matrix"])
        except (TypeError, ValueError):
            raise ValueError("event matrix must be a finite square array") from None
        if (len(matrix) not in (2, 3) or any(len(row) != len(matrix) for row in matrix)
                or not all(isfinite(value) for row in matrix for value in row)):
            raise ValueError("event matrix must be a finite 2D or 3D square array")
        pair = frozenset((source, target))
        if pair in matrices:
            raise ValueError("duplicate event edge matrix")
        matrices[pair] = matrix
    active = {frozenset(pair) for pair in record["active_edges"]}
    if set(matrices) != active:
        raise ValueError("event matrices must match the active edge set")
    return matrices


class TopologyPlayback:
    """Hold each recorded graph until the next applied switch event."""

    def __init__(self, run_directory, edges):
        all_pairs = frozenset(frozenset((edge.source, edge.target)) for edge in edges)
        path = run_directory / "subspace_topology.jsonl"
        if not path.is_file():
            metadata = json.loads((run_directory / "metadata.json").read_text(encoding="utf-8"))
            if metadata["experiment"]["topology"].get("stages"):
                raise ValueError("scheduled topology playback requires subspace_topology.jsonl")
            self.times = ()
            self.edge_sets = (all_pairs,)
            self.constraint_edge_sets = self.edge_sets
            return
        times, edge_sets, constraint_edge_sets = [], [], []
        with path.open(encoding="utf-8") as source:
            for line in source:
                record = json.loads(line)
                time_s = float(record["time_s"])
                if (not isfinite(time_s) or time_s < 0
                        or (times and time_s < times[-1])):
                    raise ValueError("topology event times must be finite and nondecreasing")
                pairs = []
                for pair in record["active_edges"]:
                    if (not isinstance(pair, list) or len(pair) != 2
                            or not all(isinstance(name, str) for name in pair)):
                        raise ValueError("topology event edges must contain two vehicle IDs")
                    pairs.append(frozenset(pair))
                active = frozenset(pairs)
                if len(active) != len(pairs) or not active <= all_pairs:
                    raise ValueError("topology event contains duplicate or unknown edges")
                matrices = event_edge_matrices(record)
                constrained = active if matrices is None else frozenset(
                    pair for pair, matrix in matrices.items()
                    if any(value != 0 for row in matrix for value in row)
                )
                times.append(time_s)
                edge_sets.append(active)
                constraint_edge_sets.append(constrained)
        if not times or times[0] != 0:
            raise ValueError("topology events must begin at time zero")
        self.times = tuple(times)
        self.edge_sets = tuple(edge_sets)
        self.constraint_edge_sets = tuple(constraint_edge_sets)

    def active_pairs(self, time_s):
        """Return active undirected pairs without interpolating graph changes."""
        index = max(0, bisect_right(self.times, time_s) - 1) if self.times else 0
        return self.edge_sets[index]

    def constraint_pairs(self, time_s):
        """Return enabled nonzero-weight constraints, excluding full-plane freedom."""
        index = max(0, bisect_right(self.times, time_s) - 1) if self.times else 0
        return self.constraint_edge_sets[index]
