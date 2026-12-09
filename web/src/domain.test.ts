import { describe, expect, it } from "vitest";
import { DEFAULT_ARENA_LIMITS, inArena, screenToNdc, toFallbackWorld } from "./coordinates";
import { loadPresets, presetMatches, savePresets, validatePositionPreset } from "./storage";

describe("地图坐标转换", () => {
  const bounds = { left: 120, top: 80, width: 800, height: 400 };
  it("使用元素偏移和 CSS 尺寸转换中心与角点", () => {
    expect(screenToNdc(520, 280, bounds)).toEqual({ x: 0, y: 0 });
    expect(screenToNdc(120, 80, bounds)).toEqual({ x: -1, y: 1 });
    expect(screenToNdc(920, 480, bounds)).toEqual({ x: 1, y: -1 });
  });
  it("兼容视图保持世界 Y 轴向上", () => {
    expect(toFallbackWorld(520, 200, bounds)).toEqual({ x: 0, y: 1 });
  });
  it("拒绝无尺寸地图与场地外目标", () => {
    expect(() => screenToNdc(0, 0, { ...bounds, width: 0 })).toThrow();
    expect(inArena({ x: 2, y: -2 })).toBe(true);
    expect(inArena({ x: 2.01, y: 0 })).toBe(false);
    expect(inArena({ x: NaN, y: 0 })).toBe(false);
  });
  it("矩形兼容视图使用等比例坐标并按轴判断边界", () => {
    const limits = DEFAULT_ARENA_LIMITS;
    const corner = toFallbackWorld(720, 120, bounds, limits);
    expect(corner).toEqual({ x: 2.5, y: 2 });
    expect(inArena(corner, limits)).toBe(true);
    expect(inArena({ x: 2.51, y: 2 }, limits)).toBe(false);
    expect(inArena({ x: 2, y: 2.01 }, limits)).toBe(false);
  });
});

describe("共享初始位置方案", () => {
  const savedPreset = {
    id: "preset-1", name: "实验起点", frame: "world",
    positions: [{ vehicleId: "car3", x: -0.6, y: 0, yaw: 0 }],
  };

  it("迁移用户保存的方案，保留清空后的结果", () => {
    const storage = new Map<string, string>([
      ["swarm-lab-real-presets:v1", JSON.stringify([savedPreset])],
      ["swarm-lab-ui:v1", JSON.stringify({ presets: [
        { ...savedPreset, id: "initial-triangle" },
        { ...savedPreset, id: "preset-2" },
      ] })],
    ]);
    const adapter = {
      getItem: (key: string) => storage.get(key) ?? null,
      setItem: (key: string, value: string) => { storage.set(key, value); },
    };
    expect(loadPresets(adapter).map((preset) => preset.id)).toEqual(["preset-1", "preset-2"]);
    savePresets(adapter, []);
    expect(loadPresets(adapter)).toEqual([]);
  });

  it("按当前车辆及场地校验方案", () => {
    expect(presetMatches(savedPreset, ["car3"])).toBe(true);
    expect(presetMatches(savedPreset, ["car6"])).toBe(false);
    expect(() => validatePositionPreset(savedPreset, 2)).not.toThrow();
    expect(() => validatePositionPreset({
      ...savedPreset, positions: [{ ...savedPreset.positions[0], x: 3 }],
    }, 2)).toThrow("场地");
  });
});
