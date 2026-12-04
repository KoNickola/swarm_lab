import type { RealConfig } from "./deviceSession";
import { coefficientErrors } from "./timeFunctions";

export const taskLabels = {
  sequence: "串行", parallel: "并行", node_position: "节点位置",
  relative_position: "相对位移", edge_length: "节点距离",
  projected_distance: "投影间距", delay: "延时", hold: "驻留", release: "释放目标",
} as const;
export type TaskKind = keyof typeof taskLabels;
export interface TaskNode {
  kind: TaskKind;
  children?: TaskNode[];
  id?: string;
  node_id?: string;
  source_id?: string;
  target_id?: string;
  target?: number | number[];
  axes?: number[];
  axis?: number[];
  gain?: number;
  weight?: number;
  tolerance?: number;
  speed_tolerance?: number;
  settle_s?: number;
  max_rate?: number;
  timeout_s?: number | null;
  hold_after_completion?: boolean;
  seconds?: number;
  goal_ids?: string[];
}
export interface TaskFeedback {
  program: TaskNode;
  mode_speed_limit: number;
  mode_acceleration_limit: number;
  regularization: number;
}
export type TaskPath = number[];

export function taskRows(root: TaskNode): { path: TaskPath; node: TaskNode }[] {
  const rows: { path: TaskPath; node: TaskNode }[] = [];
  function visit(node: TaskNode, path: TaskPath) {
    if (!node || rows.length >= 256 || path.length > 16) return;
    rows.push({ path, node });
    if (Array.isArray(node.children)) node.children.forEach((child, i) => visit(child, [...path, i]));
  }
  visit(root, []);
  return rows;
}

export function taskAt(root: TaskNode, path: TaskPath): TaskNode | undefined {
  return path.reduce<TaskNode | undefined>((node, index) => node?.children?.[index], root);
}

export function newTaskNode(kind: TaskKind, config: RealConfig, root?: TaskNode): TaskNode {
  const dimension = config.control_space === "spatial_xyz" ? 3 : 2;
  const ids = new Set(root ? taskRows(root).map(({ node }) => node.id) : []);
  let serial = 1;
  while (ids.has(`goal_${serial}`)) serial++;
  if (kind === "sequence" || kind === "parallel") return { kind, children: [] };
  if (kind === "delay") return { kind, seconds: 1 };
  if (kind === "hold") return { kind, seconds: 2, tolerance: 0.02, speed_tolerance: 0.02, timeout_s: 60 };
  if (kind === "release") return { kind, goal_ids: [] };
  const goal = { kind, id: `goal_${serial}`, gain: 0.5, weight: 1, tolerance: 0.2,
    speed_tolerance: 0.02, settle_s: 1, max_rate: 0.2, timeout_s: 60, hold_after_completion: false };
  if (kind === "node_position")
    return { ...goal, node_id: config.vehicles[0].vehicle_id, target: Array(dimension).fill(0), axes: [] };
  const ends = { source_id: config.vehicles[0].vehicle_id, target_id: config.vehicles[1]?.vehicle_id ?? config.vehicles[0].vehicle_id };
  if (kind === "relative_position") return { ...goal, ...ends, target: Array(dimension).fill(0) };
  if (kind === "edge_length") return { ...goal, ...ends, target: 0.5 };
  return { ...goal, ...ends, target: 0.5, axis: Array.from({ length: dimension }, (_, i) => i === 0 ? 1 : 0) };
}

export function changeTask(root: TaskNode, path: TaskPath, replacement: TaskNode): TaskNode {
  if (!path.length) return structuredClone(replacement);
  const next = structuredClone(root);
  const parent = taskAt(next, path.slice(0, -1));
  if (!parent?.children) throw new Error("所选任务不存在");
  parent.children[path.at(-1)!] = structuredClone(replacement);
  return next;
}

export function insertTask(root: TaskNode, path: TaskPath, node: TaskNode): { program: TaskNode; path: TaskPath } {
  const next = structuredClone(root);
  const selected = taskAt(next, path);
  if (selected?.kind === "sequence" || selected?.kind === "parallel") {
    selected.children ??= [];
    const index = selected.children.push(node) - 1;
    return { program: next, path: [...path, index] };
  }
  if (!path.length) return { program: { kind: "sequence", children: [next, node] }, path: [1] };
  const parent = taskAt(next, path.slice(0, -1))!;
  const index = path.at(-1)! + 1;
  parent.children!.splice(index, 0, node);
  return { program: next, path: [...path.slice(0, -1), index] };
}

export function removeTask(root: TaskNode, path: TaskPath): TaskNode {
  if (!path.length) return { kind: "sequence", children: [] };
  const next = structuredClone(root);
  taskAt(next, path.slice(0, -1))?.children?.splice(path.at(-1)!, 1);
  return next;
}

export function moveTask(root: TaskNode, path: TaskPath, delta: number): TaskNode {
  const next = structuredClone(root);
  const children = taskAt(next, path.slice(0, -1))?.children;
  const index = path.at(-1) ?? -1;
  if (path.length && children && index + delta >= 0 && index + delta < children.length)
    [children[index], children[index + delta]] = [children[index + delta], children[index]];
  return next;
}

/** Normalize grouped modes and legacy stacked matrices for the parameter grid. */
export function groupedTaskModes(config: RealConfig): number[][][] {
  const value = config.subspace_control.modes;
  const n = config.vehicles.length, d = config.control_space === "spatial_xyz" ? 3 : 2;
  if (!Array.isArray(value) || !value.length) return [];
  const finite = (x: unknown) => typeof x === "number" && Number.isFinite(x);
  if (Array.isArray(value[0]?.[0])) return value.every((mode) => Array.isArray(mode) && mode.length === n &&
    mode.every((entry) => Array.isArray(entry) && entry.length === d && entry.every(finite))) ? value as number[][][] : [];
  const flat = value as number[][];
  if (flat.length !== n * d || !Array.isArray(flat[0]) ||
    !flat.every((row) => Array.isArray(row) && row.length === flat[0].length && row.every(finite))) return [];
  return flat[0].map((_, mode) => Array.from({ length: n }, (_, vehicle) =>
    Array.from({ length: d }, (_, axis) => flat[vehicle * d + axis][mode])));
}

export function translationTaskModes(config: RealConfig): number[][][] {
  const d = config.control_space === "spatial_xyz" ? 3 : 2;
  return Array.from({ length: d }, (_, axis) => config.vehicles.map(() =>
    Array.from({ length: d }, (_, i) => i === axis ? 1 : 0)));
}

/** Report draft errors; domain validation remains authoritative at application time. */
export function taskMotionErrors(config: RealConfig): string[] {
  if (config.algorithm !== "subspace") return [];
  if (!config.subspace_control.task_feedback)
    return coefficientErrors(config.subspace_control.coefficients, groupedTaskModes(config).length);
  const task = config.subspace_control.task_feedback as TaskFeedback;
  const errors: string[] = [];
  const ids = config.vehicles.map((v) => v.vehicle_id);
  const d = config.control_space === "spatial_xyz" ? 3 : 2;
  const positive = (value: unknown) => typeof value === "number" && Number.isFinite(value) && value > 0;
  const vector = (value: unknown, size: number) => Array.isArray(value) && value.length === size &&
    value.every((x) => typeof x === "number" && Number.isFinite(x));
  if (!groupedTaskModes(config).length) errors.push("闭环任务需要非空任务模态。");
  const coefficients = config.subspace_control.coefficients;
  if (!Array.isArray(coefficients) || coefficients.length) errors.push("闭环任务不能同时配置模态系数或时间函数。");
  if (![task.mode_speed_limit, task.mode_acceleration_limit, task.regularization].every(positive))
    errors.push("任务限速、加速度与正则化参数须为正数。");
  let count = 0;
  function visit(node: TaskNode, depth: number, parallel: boolean) {
    if (++count > 256 || depth > 16) { if (count === 257 || depth === 17) errors.push("任务树超过 256 个节点或 16 层嵌套。"); return; }
    if (!node || typeof node.kind !== "string" || !Object.hasOwn(taskLabels, node.kind)) { errors.push("包含未知任务类型。"); return; }
    if (node.kind === "sequence" || node.kind === "parallel") {
      if (!Array.isArray(node.children) || !node.children.length) errors.push("串行或并行组不能为空，请添加子任务。");
      if (Array.isArray(node.children)) node.children.forEach((child) => visit(child, depth + 1, parallel || node.kind === "parallel"));
      return;
    }
    if (node.kind === "release") {
      if (!Array.isArray(node.goal_ids) || !node.goal_ids.length || node.goal_ids.some((id) => typeof id !== "string" || !id.trim())) errors.push("释放任务需填写目标 ID。");
      return;
    }
    if (node.timeout_s !== undefined && node.timeout_s !== null && !positive(node.timeout_s)) errors.push("任务超时须为正数或留空。");
    if (node.kind === "delay" || node.kind === "hold") {
      if (!positive(node.seconds)) errors.push("延时或驻留时间须为正数。");
      if (node.kind === "hold" && (parallel || !positive(node.tolerance) || !positive(node.speed_tolerance)))
        errors.push("驻留不能放在并行组内，且容差须为正数。");
      return;
    }
    if (typeof node.id !== "string" || !node.id.trim()) errors.push("目标 ID 不能为空。");
    if (![node.gain, node.weight, node.tolerance, node.speed_tolerance, node.settle_s, node.max_rate].every(positive))
      errors.push(`${node.id || "目标"} 的增益、权重、容差、稳定时间和变化率须为正数。`);
    if (node.kind === "node_position") {
      const axes = Array.isArray(node.axes) && node.axes.length ? node.axes : Array.from({ length: d }, (_, i) => i);
      if (!ids.includes(node.node_id ?? "") || new Set(axes).size !== axes.length || axes.some((a) => !Number.isInteger(a) || a < 0 || a >= d) || !vector(node.target, axes.length))
        errors.push(`${node.id} 的车辆、坐标轴或目标坐标无效。`);
    } else {
      if (!ids.includes(node.source_id ?? "") || !ids.includes(node.target_id ?? "") || node.source_id === node.target_id)
        errors.push(`${node.id} 需要两个不同的有效车辆编号。`);
      if (node.kind === "relative_position" ? !vector(node.target, d) : typeof node.target !== "number" || !Number.isFinite(node.target))
        errors.push(`${node.id} 的目标值无效。`);
      if (node.kind === "edge_length" && !positive(node.target)) errors.push("节点距离目标须为正数。");
      if (node.kind === "projected_distance" && (!vector(node.axis, d) || !node.axis?.some((x) => x !== 0)))
        errors.push("投影轴须为非零向量。");
    }
  }
  visit(task.program, 0, false);
  return [...new Set(errors)];
}
