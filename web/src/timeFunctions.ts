/** Declarative scalar functions use the planner's elapsed control time in seconds. */
export interface TimeSegment {
  start_s: number;
  end_s: number | null;
  value: number;
  ramp_s: number;
  curve: "step" | "linear" | "cosine";
}
export type TimeFunction = {
  kind: "segments"; repeat_s: number | null; segments: TimeSegment[];
} | {
  kind: "sine"; start_s: number; end_s: number | null;
  offset: number; amplitude: number; period_s: number; phase_rad: number;
};
export type TimeCoefficient = { $time_function: TimeFunction };
export type PythonCoefficient = { $callable: string; $time_function?: TimeFunction };
export type ModeCoefficient = number | TimeCoefficient | PythonCoefficient;

export function defaultTimeFunction(kind: TimeFunction["kind"]): TimeFunction {
  return kind === "segments"
    ? { kind, repeat_s: null, segments: [{ start_s: 5, end_s: 8, value: 0.1, ramp_s: 0.25, curve: "cosine" }] }
    : { kind, start_s: 5, end_s: null, offset: 0, amplitude: 0.1, period_s: 4, phase_rad: 0 };
}

export function isPythonCoefficient(value: unknown): value is PythonCoefficient {
  return Boolean(value && typeof value === "object" && Object.keys(value).every((key) => key === "$callable" || key === "$time_function") &&
    "$callable" in value && typeof value.$callable === "string");
}

export function timeFunctionErrors(value: unknown): string[] {
  const errors: string[] = [];
  const finite = (x: unknown): x is number => typeof x === "number" && Number.isFinite(x);
  if (!value || typeof value !== "object") return ["时间函数必须是对象。"];
  const spec = value as Record<string, any>;
  const keys = (names: string[]) => Object.keys(spec).sort().join() === names.sort().join();
  if (spec.kind === "segments") {
    if (!keys(["kind", "repeat_s", "segments"])) errors.push("分段时间函数字段无效。");
    if (spec.repeat_s !== null && (!finite(spec.repeat_s) || spec.repeat_s <= 0)) errors.push("循环周期须为正数或留空。");
    if (!Array.isArray(spec.segments) || !spec.segments.length || spec.segments.length > 128) return [...errors, "需要 1 至 128 个时间段。"];
    let previousEnd = 0;
    for (const [index, segment] of spec.segments.entries()) {
      if (!segment || typeof segment !== "object" || Object.keys(segment).sort().join() !== "curve,end_s,ramp_s,start_s,value" ||
        ![segment.start_s, segment.value, segment.ramp_s].every(finite) || segment.end_s !== null && !finite(segment.end_s)) {
        errors.push("时间段须包含开始、结束、系数、渐变时间与曲线，数值必须有限。"); continue;
      }
      const end = segment.end_s === null ? Infinity : segment.end_s;
      if (segment.end_s === null && (index !== spec.segments.length - 1 || spec.repeat_s !== null))
        errors.push("仅不循环的最后一段可不设结束时间。");
      if (segment.start_s < 0 || segment.start_s < previousEnd || end <= segment.start_s)
        errors.push("时间段须按时间排列且不能重叠，结束时间须晚于开始时间。");
      if (!["step", "linear", "cosine"].includes(segment.curve)) errors.push("未知渐变曲线。");
      if (segment.ramp_s < 0 || segment.ramp_s > (end - segment.start_s) / 2 ||
          (segment.curve === "step" && segment.ramp_s !== 0)) errors.push("渐变时间须在 0 到时间段长度的一半之间，阶跃须为 0。");
      previousEnd = end;
    }
    if (finite(spec.repeat_s) && spec.repeat_s < previousEnd) errors.push("循环周期不能短于最后时间段的结束时间。");
  } else if (spec.kind === "sine") {
    if (!keys(["kind", "start_s", "end_s", "offset", "amplitude", "period_s", "phase_rad"])) errors.push("正弦时间函数字段无效。");
    if (![spec.start_s, spec.offset, spec.amplitude, spec.period_s, spec.phase_rad].every(finite) || spec.start_s < 0 || spec.period_s <= 0)
      errors.push("正弦参数须为有限数，开始时间非负，周期为正数。");
    if (spec.end_s !== null && (!finite(spec.end_s) || spec.end_s <= spec.start_s)) errors.push("结束时间须晚于开始时间或留空。");
  } else errors.push("未知时间函数类型。");
  return [...new Set(errors)];
}

export function coefficientErrors(value: unknown, count: number): string[] {
  if (isPythonCoefficient(value)) return [];
  if (!Array.isArray(value) || value.length !== count) return ["模态系数数量须与运动模态一致。"];
  return value.flatMap((item, i) => {
    if (typeof item === "number" && Number.isFinite(item) || isPythonCoefficient(item) && !("$time_function" in item)) return [];
    const errors = item && typeof item === "object" && (Object.keys(item).join() === "$time_function" || isPythonCoefficient(item))
      ? timeFunctionErrors(item.$time_function) : ["系数须为有限数、时间函数或原 Python 引用。"];
    return errors.map((error) => `模态 ${i + 1}：${error}`);
  });
}

/** This preview mirrors the bridge adapter; it never dispatches movement commands. */
export function evaluateTimeFunction(spec: TimeFunction, time: number): number {
  if (time < 0) return 0;
  if (spec.kind === "sine") {
    if (time < spec.start_s || spec.end_s !== null && time >= spec.end_s) return 0;
    return spec.offset + spec.amplitude * Math.sin(2 * Math.PI * ((time - spec.start_s) % spec.period_s) / spec.period_s + spec.phase_rad);
  }
  const t = spec.repeat_s === null ? time : time % spec.repeat_s;
  for (const segment of spec.segments) {
    const end = segment.end_s === null ? Infinity : segment.end_s;
    if (t >= segment.start_s && t < end) {
      const ramp = segment.ramp_s;
      const fraction = ramp ? Math.min(t - segment.start_s, end - t, ramp) / ramp : 1;
      const factor = !ramp || segment.curve === "step" ? 1
        : segment.curve === "linear" ? fraction : (1 - Math.cos(Math.PI * fraction)) / 2;
      return segment.value * factor;
    }
  }
  return 0;
}

export function previewDuration(spec: TimeFunction): number {
  return spec.kind === "segments" ? spec.repeat_s ?? Math.max(1, ...spec.segments.map((s) => s.end_s ?? s.start_s + Math.max(5, s.ramp_s * 2))) + 1
    : spec.end_s ?? spec.start_s + spec.period_s * 2;
}
