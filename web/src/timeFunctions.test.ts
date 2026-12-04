import { describe, expect, it } from "vitest";
import { coefficientErrors, defaultTimeFunction, evaluateTimeFunction, previewDuration, timeFunctionErrors, type TimeFunction } from "./timeFunctions";

describe("声明式时间函数", () => {
  it("两端渐变、间隙、负速度和循环与 bridge 语义一致", () => {
    const spec: TimeFunction = { kind: "segments", repeat_s: 6, segments: [
      { start_s: 1, end_s: 3, value: 0.2, ramp_s: 0.5, curve: "cosine" },
      { start_s: 4, end_s: 5, value: -0.1, ramp_s: 0, curve: "step" },
    ] };
    expect(timeFunctionErrors(spec)).toEqual([]);
    for (const time of [-1, 0, 1, 3, 5, 6]) expect(evaluateTimeFunction(spec, time)).toBe(0);
    for (const time of [1.25, 2.75, 7.25]) expect(evaluateTimeFunction(spec, time)).toBeCloseTo(0.1);
    expect(evaluateTimeFunction(spec, 4)).toBe(-0.1);
    expect(previewDuration(spec)).toBe(6);
    spec.segments[0].curve = "linear";
    expect(evaluateTimeFunction(spec, 1.125)).toBeCloseTo(0.05);
  });

  it("正弦使用局部时间、相位、可选结束时间", () => {
    const spec: TimeFunction = { kind: "sine", start_s: 1, end_s: 5, offset: 0.01, amplitude: 0.1, period_s: 2, phase_rad: 0 };
    expect(evaluateTimeFunction(spec, 0)).toBe(0);
    expect(evaluateTimeFunction(spec, 1.5)).toBeCloseTo(0.11);
    expect(evaluateTimeFunction(spec, 2.5)).toBeCloseTo(-0.09);
    expect(evaluateTimeFunction(spec, 5)).toBe(0);
    spec.end_s = null;
    spec.phase_rad = Math.PI / 2;
    expect(evaluateTimeFunction(spec, 1)).toBeCloseTo(0.11);
  });

  it("禁止重叠、短循环、过长渐变以及畸形 JSON", () => {
    const raw = defaultTimeFunction("segments");
    expect(timeFunctionErrors(raw)).toEqual([]);
    for (const value of [null, {}, { kind: "eval" }, { ...raw, segments: null }, { ...raw, segments: [null] },
      { ...raw, repeat_s: 1 }, { ...raw, segments: [{ start_s: 0, end_s: 1, value: 1, ramp_s: 1, curve: "linear" }] },
      { ...defaultTimeFunction("sine"), period_s: 0 }]) {
      expect(() => timeFunctionErrors(value)).not.toThrow();
      expect(timeFunctionErrors(value).length).toBeGreaterThan(0);
    }
    expect(coefficientErrors([0, { $time_function: raw }, { $callable: "configs.x.f" }], 3)).toEqual([]);
    expect(coefficientErrors([true], 1).length).toBeGreaterThan(0);
    expect(coefficientErrors([], 1).length).toBeGreaterThan(0);
  });

  it("JSON 保存还原保留活动时间函数与数值", () => {
    const values = [0, { $time_function: defaultTimeFunction("segments") }, { $time_function: defaultTimeFunction("sine") }];
    const restored = JSON.parse(JSON.stringify(values));
    expect(restored).toEqual(values);
    expect(coefficientErrors(restored, 3)).toEqual([]);
  });

  it("源函数可携带分段参数，末段留空表示持续运行且不能循环", () => {
    const spec: TimeFunction = { kind: "segments", repeat_s: null, segments: [
      { start_s: 0, end_s: 5, value: 0, ramp_s: 0, curve: "step" },
      { start_s: 5, end_s: null, value: 0.2, ramp_s: 0, curve: "step" },
    ] };
    expect(timeFunctionErrors(spec)).toEqual([]);
    expect(coefficientErrors([{ $callable: "configs.x.speed", $time_function: spec }], 1)).toEqual([]);
    expect(evaluateTimeFunction(spec, 4.99)).toBe(0);
    expect(evaluateTimeFunction(spec, 5)).toBe(0.2);
    expect(evaluateTimeFunction(spec, 10000)).toBe(0.2);
    expect(previewDuration(spec)).toBeGreaterThan(5);
    spec.repeat_s = 10;
    expect(timeFunctionErrors(spec).join()).toContain("最后一段");
    expect(coefficientErrors([{ $callable: "configs.x.speed", $time_function: spec }], 1).length).toBeGreaterThan(0);
  });
});
