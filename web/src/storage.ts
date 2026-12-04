import { defaultPresets, makeDraft, TEMPLATE_INFO } from "./templates";
import type {
  ExperimentDraft,
  InitialPosePreset,
  LocalBundle,
  TemplateId,
} from "./types";

export const STORAGE_KEY = "swarm-lab-ui:v1";
const object = (value: unknown): value is Record<string, unknown> =>
  !!value && typeof value === "object" && !Array.isArray(value);
const finite = (value: unknown, min: number, max: number): value is number =>
  typeof value === "number" &&
  Number.isFinite(value) &&
  value >= min &&
  value <= max;
const text = (value: unknown): value is string =>
  typeof value === "string" && value.trim().length > 0 && value.length <= 100;

export function validateDraft(
  value: unknown,
): asserts value is ExperimentDraft {
  if (
    !object(value) ||
    !text(value.name) ||
    !["triangle", "rectangle", "switching"].includes(String(value.template))
  )
    throw new Error("实验名称或模板无效");
  if (
    !["bearing", "bearing_projection", "subspace"].includes(
      String(value.algorithm),
    )
  )
    throw new Error("算法选项无效");
  if (
    !finite(value.controlHz, 1, 200) ||
    !finite(value.speedLimit, 0.01, 0.3) ||
    !finite(value.spacing, 0.3, 1.5) ||
    !finite(value.gain, 0.01, 10)
  )
    throw new Error(
      "参数范围：频率 1–200 Hz、速度 0.01–0.30 m/s、尺度 0.3–1.5 m、增益 0.01–10",
    );
  if (
    ![value.freeX, value.freeY, value.biasX, value.biasY].every((v) =>
      finite(v, -10, 10),
    ) ||
    Math.hypot(value.freeX as number, value.freeY as number) < 1e-8
  )
    throw new Error("子空间方向必须为非零有限向量");
  const ids = TEMPLATE_INFO[value.template as TemplateId].ids;
  if (
    !Array.isArray(value.vehicles) ||
    value.vehicles.length !== ids.length ||
    value.vehicles.some(
      (v, i) =>
        !object(v) ||
        v.id !== ids[i] ||
        !text(v.address) ||
        !["leader", "follower", "peer"].includes(String(v.role)),
    )
  )
    throw new Error("车辆列表与模板不匹配");
  if (
    typeof value.switching !== "boolean" ||
    !Array.isArray(value.stages) ||
    !value.stages.length ||
    value.stages.length > 8
  )
    throw new Error("拓扑阶段数量必须为 1–8");
  let previous = -1;
  for (const [i, stage] of value.stages.entries()) {
    if (
      !object(stage) ||
      !text(stage.name) ||
      !finite(stage.startS, 0, 3600) ||
      (i === 0 && stage.startS !== 0) ||
      stage.startS <= previous ||
      !["ring", "star", "chain", "complete"].includes(String(stage.pattern))
    )
      throw new Error("阶段必须从 0 秒开始，时间严格递增");
    previous = stage.startS;
  }
  if (
    value.repeatPeriod !== null &&
    (!finite(value.repeatPeriod, 0.1, 7200) || value.repeatPeriod <= previous)
  )
    throw new Error("循环周期必须大于最后阶段的开始时间");
}
export function validatePreset(
  value: unknown,
): asserts value is InitialPosePreset {
  validatePositionPreset(value, 2);
}
export function validatePositionPreset(
  value: unknown,
  limit: number,
): asserts value is InitialPosePreset {
  if (
    !object(value) ||
    !text(value.id) ||
    !text(value.name) ||
    value.frame !== "world" ||
    !Array.isArray(value.positions) ||
    !value.positions.length ||
    value.positions.length > 8
  )
    throw new Error("初始位置方案格式无效");
  const ids = new Set();
  for (const p of value.positions) {
    if (
      !object(p) ||
      !text(p.vehicleId) ||
      ids.has(p.vehicleId) ||
      !finite(p.x, -limit, limit) ||
      !finite(p.y, -limit, limit) ||
      !finite(p.yaw, -Math.PI, Math.PI)
    )
      throw new Error("初始位置必须位于场地内，且车辆 ID 不重复");
    ids.add(p.vehicleId);
  }
}
export function parseBundle(raw: string): LocalBundle {
  if (raw.length > 500_000) throw new Error("配置文件超过 500 KB");
  const value: unknown = JSON.parse(raw);
  if (
    !object(value) ||
    value.version !== 1 ||
    !Array.isArray(value.presets) ||
    value.presets.length > 100 ||
    typeof value.selectedPresetId !== "string"
  )
    throw new Error("配置文件版本或结构无效");
  validateDraft(value.draft);
  value.presets.forEach(validatePreset);
  if (new Set(value.presets.map((p) => p.id)).size !== value.presets.length)
    throw new Error("初始位置方案 ID 重复");
  if (
    value.selectedPresetId &&
    !value.presets.some((p) => p.id === value.selectedPresetId)
  )
    throw new Error("选中的初始位置方案不存在");
  return value as unknown as LocalBundle;
}
export function defaultBundle(): LocalBundle {
  return {
    version: 1,
    draft: makeDraft(),
    presets: defaultPresets(),
    selectedPresetId: "initial-triangle",
  };
}
export function loadBundle(storage: Pick<Storage, "getItem">): {
  bundle: LocalBundle;
  error?: string;
} {
  try {
    const raw = storage.getItem(STORAGE_KEY);
    return { bundle: raw ? parseBundle(raw) : defaultBundle() };
  } catch {
    return {
      bundle: defaultBundle(),
      error: "本地配置不可用，已加载默认演示。可重新保存配置。",
    };
  }
}
export function saveBundle(
  storage: Pick<Storage, "setItem">,
  bundle: LocalBundle,
): void {
  const raw = JSON.stringify(bundle);
  parseBundle(raw);
  try {
    storage.setItem(STORAGE_KEY, raw);
  } catch {
    throw new Error("浏览器无法保存配置，请使用 JSON 导出备份");
  }
}
export function presetMatches(
  preset: InitialPosePreset,
  ids: string[],
): boolean {
  return (
    preset.positions.length === ids.length &&
    ids.every((id) => preset.positions.some((p) => p.vehicleId === id))
  );
}
