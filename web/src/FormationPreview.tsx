import type { Point, RigidBody } from "./types";
import type { RealConfig } from "./deviceSession";

/** Older bridges expose the raw vectors. Draw them only if they close consistently. */
export function legacyBearingFormation(config: RealConfig): Record<string, Point> | null {
  const { topology, vehicles } = config;
  if (config.algorithm === "subspace" || config.control_space !== "planar_xy" || vehicles.length < 2) return null;
  const adjacency = topology.adjacency_matrix;
  const matrix = topology.bearing_matrix;
  if (!Array.isArray(adjacency) || !Array.isArray(matrix)) return null;
  const neighbors: { target: number; dx: number; dy: number }[][] = vehicles.map(() => []);
  for (let i = 0; i < vehicles.length; i++) {
    for (let j = 0; j < vehicles.length; j++) {
      if (!adjacency[i]?.[j]) continue;
      const vector = matrix[i]?.[j];
      if (!Array.isArray(vector)) return null;
      const [dx, dy] = vector;
      if (!Number.isFinite(dx) || !Number.isFinite(dy) || Math.hypot(dx, dy) < 1e-9) return null;
      neighbors[i].push({ target: j, dx, dy });
      neighbors[j].push({ target: i, dx: -dx, dy: -dy });
    }
  }
  const points = new Map<number, Point>([[0, { x: 0, y: 0 }]]);
  const queue = [0];
  for (const i of queue) {
    const source = points.get(i)!;
    for (const { target, dx, dy } of neighbors[i]) {
      const next = { x: source.x + dx, y: source.y + dy };
      const point = points.get(target);
      if (point) {
        if (Math.hypot(point.x - next.x, point.y - next.y) > 1e-7) return null;
      } else {
        points.set(target, next);
        queue.push(target);
      }
    }
  }
  if (points.size !== vehicles.length) return null;
  return Object.fromEntries(vehicles.map(({ vehicle_id }, i) => [vehicle_id, points.get(i)!]));
}

type Props = {
  bodies: RigidBody[];
  edges: [string, string][];
  formation: Record<string, Point> | null;
};

export default function FormationPreview({ bodies, edges, formation }: Props) {
  const points = bodies.map(({ id }) => formation?.[id]);
  const positions = new Map<string, Point>();
  const showGeometry = points.length > 1 && points.every((point) => point && Number.isFinite(point.x) && Number.isFinite(point.y));
  if (showGeometry) {
    const xs = points.map((p) => p!.x), ys = points.map((p) => p!.y);
    const left = Math.min(...xs), right = Math.max(...xs);
    const bottom = Math.min(...ys), top = Math.max(...ys);
    const scale = Math.min(106 / (right - left), 62 / (top - bottom));
    if (Number.isFinite(scale)) {
      bodies.forEach(({ id }, i) => positions.set(id, {
        x: 70 + (xs[i] - (left + right) / 2) * scale,
        y: 48 - (ys[i] - (bottom + top) / 2) * scale,
      }));
    }
  }
  const hasGeometry = positions.size > 0;
  if (!hasGeometry) {
    bodies.forEach(({ id }, i) => {
      const angle = i / bodies.length * 2 * Math.PI - Math.PI / 2;
      positions.set(id, { x: 70 + Math.cos(angle) * 45, y: 48 + Math.sin(angle) * 29 });
    });
  }
  const drawn = new Set<string>();
  return <svg viewBox="0 0 140 96" role="img" aria-label={hasGeometry ? "期望构型参考图（世界 XY）" : "当前拓扑连接示意图"}>
    {edges.map(([a, b]) => {
      const p = positions.get(a), q = positions.get(b);
      const key = JSON.stringify([a, b].sort());
      if (!p || !q || drawn.has(key)) return null;
      drawn.add(key);
      return <line key={key} x1={p.x} y1={p.y} x2={q.x} y2={q.y} stroke="var(--color-map-topology)" strokeWidth="1.5" />;
    })}
    {bodies.map((body) => {
      const p = positions.get(body.id)!;
      const labelY = p.y + (p.y > 68 ? 14 : -8);
      return <g key={body.id}>
        <title>{body.id}</title>
        <circle cx={p.x} cy={p.y} r="5" fill={body.color} stroke="var(--color-paper-2)" strokeWidth="2" />
        {hasGeometry && bodies.length <= 4 && <text className="formation-label" x={p.x} y={labelY} textAnchor="middle">{body.id}</text>}
      </g>;
    })}
  </svg>;
}
