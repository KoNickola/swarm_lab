import type {
  ExperimentDraft,
  InitialPosePreset,
  Pattern,
  RigidBody,
  TemplateId,
} from "./types";

export const ARENA = { min: -2, max: 2 };
export const COLORS = [
  "#71dfbc",
  "#86aaff",
  "#e8b975",
  "#cf9bf5",
  "#f184a1",
  "#78d3e4",
];
export const TEMPLATE_INFO: Record<
  TemplateId,
  { name: string; subtitle: string; ids: string[] }
> = {
  triangle: {
    name: "三车 · 三角构型",
    subtitle: "BEARING FORMATION",
    ids: ["car3", "car6", "car7"],
  },
  rectangle: {
    name: "四车 · 矩形子空间",
    subtitle: "SUBSPACE FORMATION",
    ids: ["car1", "car4", "car6", "car7"],
  },
  switching: {
    name: "六车 · 切换直线",
    subtitle: "SWITCHING TOPOLOGY",
    ids: ["car1", "car2", "car3", "car5", "car6", "car8"],
  },
};
export const PATTERN_LABELS: Record<Pattern, string> = {
  ring: "环形",
  star: "星形",
  chain: "链形",
  complete: "完全图",
};

export function makeDraft(template: TemplateId = "triangle"): ExperimentDraft {
  return {
    name: `${TEMPLATE_INFO[template].name}演示`,
    template,
    algorithm: template === "triangle" ? "bearing" : "subspace",
    controlHz: 50,
    speedLimit: 0.3,
    spacing: 1.2,
    gain: 1.0,
    freeX: 2,
    freeY: 1,
    biasX: 0,
    biasY: 0,
    switching: template === "switching",
    repeatPeriod: null,
    stages: [
      { name: "环形网络", startS: 0, pattern: "ring" },
      { name: "星形网络", startS: 2, pattern: "star" },
      { name: "链形网络", startS: 4, pattern: "chain" },
      ...(template === "switching"
        ? [{ name: "完全网络", startS: 6, pattern: "complete" as const }]
        : []),
    ],
    vehicles: TEMPLATE_INFO[template].ids.map((id, i) => ({
      id,
      address: `10.1.1.${80 + Number(id.slice(3))}`,
      role:
        template === "triangle" ? (i === 0 ? "leader" : "follower") : "peer",
    })),
  };
}

export function seedBodies(config: ExperimentDraft): RigidBody[] {
  const positions =
    config.template === "triangle"
      ? [
          [-0.82, -0.55],
          [-0.26, 0.74],
          [0.87, -0.24],
        ]
      : config.template === "rectangle"
        ? [
            [-0.92, -0.65],
            [0.73, -0.53],
            [0.93, 0.64],
            [-0.61, 0.79],
          ]
        : [
            [-1.3, -0.66],
            [-0.76, 0.4],
            [-0.12, -0.72],
            [0.32, 0.7],
            [0.9, -0.1],
            [1.3, 0.8],
          ];
  const scale = config.spacing / 1.2;
  return config.vehicles.map((vehicle, i) => ({
    id: vehicle.id,
    role: vehicle.role,
    color: COLORS[i % COLORS.length],
    x: positions[i][0] * scale,
    y: positions[i][1] * scale,
    z: 0.04,
    yaw: [0.25, 2.15, -0.6, 1.0, -1.3, 0.7][i],
    vx: 0,
    vy: 0,
    online: true,
    trail: [],
  }));
}

export function defaultPresets(): InitialPosePreset[] {
  return (Object.keys(TEMPLATE_INFO) as TemplateId[]).map((template) => {
    const points =
      template === "triangle"
        ? [
            [-0.6, -0.5],
            [-0.6, 0.7],
            [0.6, -0.5],
          ]
        : template === "rectangle"
          ? [
              [-0.7, -0.5],
              [0.7, -0.5],
              [0.7, 0.5],
              [-0.7, 0.5],
            ]
          : [
              [-1.25, -0.625],
              [-0.75, -0.375],
              [-0.25, -0.125],
              [0.25, 0.125],
              [0.75, 0.375],
              [1.25, 0.625],
            ];
    return {
      id: `initial-${template}`,
      name: `${TEMPLATE_INFO[template].name} · 初始位置`,
      frame: "world",
      positions: TEMPLATE_INFO[template].ids.map((vehicleId, i) => ({
        vehicleId,
        x: points[i][0],
        y: points[i][1],
        yaw: 0,
      })),
    };
  });
}

export function stageAt(config: ExperimentDraft, elapsed: number): number {
  if (config.algorithm !== "subspace" || !config.switching) return 0;
  const time = config.repeatPeriod ? elapsed % config.repeatPeriod : elapsed;
  return Math.max(
    0,
    config.stages.findLastIndex((stage) => stage.startS <= time),
  );
}

export function topologyEdges(
  config: ExperimentDraft,
  elapsed: number,
): [string, string][] {
  const ids = config.vehicles.map((v) => v.id);
  const pattern =
    config.algorithm === "subspace"
      ? config.switching
        ? config.stages[stageAt(config, elapsed)].pattern
        : "ring"
      : "complete";
  if (pattern === "complete")
    return ids.flatMap((id, i) =>
      ids.slice(i + 1).map((other) => [id, other] as [string, string]),
    );
  if (pattern === "star") return ids.slice(1).map((id) => [ids[0], id]);
  const edges: [string, string][] = ids.slice(1).map((id, i) => [ids[i], id]);
  if (pattern === "ring" && ids.length > 2)
    edges.push([ids[ids.length - 1], ids[0]]);
  return edges;
}
