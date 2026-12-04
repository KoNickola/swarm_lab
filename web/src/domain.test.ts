import { describe, expect, it } from "vitest";
import { inArena, screenToNdc, toFallbackWorld } from "./coordinates";
import { createSimulation, simulationReducer } from "./simulation";
import {
  defaultBundle,
  loadBundle,
  parseBundle,
  presetMatches,
  saveBundle,
  STORAGE_KEY,
  validateDraft,
} from "./storage";
import { defaultPresets, makeDraft, stageAt, topologyEdges } from "./templates";
import type { SimulationState } from "./types";

const advance = (initial: SimulationState, seconds: number) => {
  let state = initial;
  for (let i = 0; i < Math.ceil(seconds / 0.05); i++)
    state = simulationReducer(state, { type: "tick", dt: 0.05 });
  return state;
};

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
});

describe("配置持久化与导入边界", () => {
  it("越界草稿保留车辆组匹配，保存时再显示校验错误", () => {
    const bundle = defaultBundle();
    bundle.presets[0].positions[0].x = 3;
    expect(presetMatches(bundle.presets[0], ["car3", "car6", "car7"])).toBe(
      true,
    );
    expect(() => parseBundle(JSON.stringify(bundle))).toThrow("场地");
  });
  it("全部模板及初始位置方案可无损导入导出", () => {
    for (const template of ["triangle", "rectangle", "switching"] as const) {
      const bundle = { ...defaultBundle(), draft: makeDraft(template) };
      expect(parseBundle(JSON.stringify(bundle))).toEqual(bundle);
      expect(
        defaultPresets().filter((p) =>
          presetMatches(
            p,
            bundle.draft.vehicles.map((v) => v.id),
          ),
        ),
      ).toHaveLength(1);
    }
  });
  it("配置以单个版本化存储项写入", () => {
    const items = new Map<string, string>();
    saveBundle(
      {
        setItem: (key, value) => {
          items.set(key, value);
        },
      },
      defaultBundle(),
    );
    expect(items.size).toBe(1);
    expect(items.has(STORAGE_KEY)).toBe(true);
    expect(
      loadBundle({ getItem: (key) => items.get(key) ?? null }).bundle,
    ).toEqual(defaultBundle());
  });
  it("损坏和受限存储返回默认配置及可见错误", () => {
    const corrupt = loadBundle({ getItem: () => "{invalid" });
    expect(corrupt.bundle).toEqual(defaultBundle());
    expect(corrupt.error).toBeTruthy();
    expect(
      loadBundle({
        getItem: () => {
          throw new Error("blocked");
        },
      }).error,
    ).toBeTruthy();
    expect(() =>
      saveBundle(
        {
          setItem: () => {
            throw new Error("quota");
          },
        },
        defaultBundle(),
      ),
    ).toThrow("JSON");
  });
  it("无已存配置时加载默认方案", () => {
    expect(loadBundle({ getItem: () => null })).toEqual({
      bundle: defaultBundle(),
    });
  });
  it("拒绝未知版本、过大输入、重复方案和悬空选择", () => {
    expect(() =>
      parseBundle(JSON.stringify({ ...defaultBundle(), version: 2 })),
    ).toThrow();
    expect(() => parseBundle(" ".repeat(500001))).toThrow("500 KB");
    const duplicate = defaultBundle();
    duplicate.presets.push(duplicate.presets[0]);
    expect(() => parseBundle(JSON.stringify(duplicate))).toThrow("ID");
    expect(() =>
      parseBundle(
        JSON.stringify({ ...defaultBundle(), selectedPresetId: "missing" }),
      ),
    ).toThrow("不存在");
  });
  it("拒绝重复车辆、场地外位置与非有限数值", () => {
    const bundle = defaultBundle();
    bundle.presets[0].positions[1].vehicleId = "car3";
    expect(() => parseBundle(JSON.stringify(bundle))).toThrow("ID");
    const outside = defaultBundle();
    outside.presets[0].positions[0].x = 3;
    expect(() => parseBundle(JSON.stringify(outside))).toThrow("场地");
    expect(() => validateDraft({ ...makeDraft(), gain: Infinity })).toThrow();
  });
  it("校验参数范围、非零自由方向及阶段顺序", () => {
    for (const patch of [
      { speedLimit: 0 },
      { spacing: 2 },
      { gain: 0 },
      { freeX: 0, freeY: 0 },
    ])
      expect(() => validateDraft({ ...makeDraft(), ...patch })).toThrow();
    const draft = makeDraft("switching");
    draft.stages[1].startS = 0;
    expect(() => validateDraft(draft)).toThrow("严格递增");
    expect(() =>
      validateDraft({ ...makeDraft("switching"), repeatPeriod: 2 }),
    ).toThrow("循环周期");
  });
});

describe("演示状态切换", () => {
  it("待机不移动，启动后产生轨迹，停止保持位置", () => {
    const start = createSimulation(makeDraft(), 0);
    expect(advance(start, 1).bodies).toEqual(start.bodies);
    const running = advance(simulationReducer(start, { type: "start" }), 1);
    expect(running.elapsed).toBeCloseTo(1);
    expect(running.bodies[0].trail.length).toBeGreaterThan(0);
    const stopped = simulationReducer(running, { type: "stop" });
    expect(advance(stopped, 3).bodies).toEqual(stopped.bodies);
    expect(stopped.bodies.every((b) => b.vx === 0 && b.vy === 0)).toBe(true);
  });
  it("急停阻止启动、移动、应用配置和普通停止，解除后仍待机", () => {
    const initial = createSimulation(makeDraft(), 0);
    const estop = simulationReducer(initial, { type: "estop" });
    expect(simulationReducer(estop, { type: "start" })).toBe(estop);
    expect(
      simulationReducer(estop, {
        type: "move",
        targets: [{ vehicleId: "car3", x: 0, y: 0 }],
        reset: false,
      }),
    ).toBe(estop);
    expect(
      simulationReducer(estop, {
        type: "apply",
        config: makeDraft("rectangle"),
      }),
    ).toBe(estop);
    expect(simulationReducer(estop, { type: "stop" })).toBe(estop);
    const cleared = advance(
      simulationReducer(estop, { type: "clear-estop" }),
      1,
    );
    expect(cleared.mode).toBe("idle");
    expect(cleared.bodies).toEqual(initial.bodies);
  });
  it("点选移动只改变指定车辆，到达后停止", () => {
    const initial = createSimulation(makeDraft(), 0);
    const moving = simulationReducer(initial, {
      type: "move",
      targets: [{ vehicleId: "car3", x: -0.7, y: -0.5 }],
      reset: false,
    });
    const done = advance(moving, 2);
    expect(done.mode).toBe("idle");
    expect(done.motion).toBeNull();
    expect(done.bodies[0].x).toBeCloseTo(-0.7);
    expect(done.bodies[0].y).toBeCloseTo(-0.5);
    expect(done.bodies[1]).toEqual(initial.bodies[1]);
    expect(done.bodies[2]).toEqual(initial.bodies[2]);
  });
  it("复位一次只移动一辆车，全部完成后结束", () => {
    const initial = createSimulation(makeDraft(), 0);
    const targets = initial.bodies.map((b) => ({
      vehicleId: b.id,
      x: b.x + 0.12,
      y: b.y,
    }));
    const resetting = simulationReducer(initial, {
      type: "move",
      targets,
      reset: true,
    });
    const halfway = advance(resetting, 0.2);
    expect(halfway.bodies[0].x).toBeGreaterThan(initial.bodies[0].x);
    expect(halfway.bodies[1]).toEqual(initial.bodies[1]);
    const done = advance(halfway, 3);
    expect(done.mode).toBe("idle");
    targets.forEach((target, i) =>
      expect(done.bodies[i].x).toBeCloseTo(target.x),
    );
    expect(done.events.some((e) => e.message === "全部车辆复位演示完成")).toBe(
      true,
    );
  });
  it("取消与急停不会在后续 tick 恢复任务", () => {
    const initial = createSimulation(makeDraft(), 0);
    const moving = advance(
      simulationReducer(initial, {
        type: "move",
        targets: [{ vehicleId: "car3", x: 1, y: 1 }],
        reset: false,
      }),
      0.3,
    );
    for (const type of ["stop", "estop"] as const) {
      const stopped = simulationReducer(moving, { type });
      expect(advance(stopped, 5).bodies).toEqual(stopped.bodies);
      expect(stopped.motion).toBeNull();
    }
  });
  it("拒绝无效目标、重复车辆以及运行中的新任务", () => {
    const initial = createSimulation(makeDraft(), 0);
    for (const targets of [
      [],
      [{ vehicleId: "missing", x: 0, y: 0 }],
      [{ vehicleId: "car3", x: 4, y: 0 }],
      [
        { vehicleId: "car3", x: 0, y: 0 },
        { vehicleId: "car3", x: 1, y: 1 },
      ],
    ])
      expect(
        simulationReducer(initial, { type: "move", targets, reset: false }),
      ).toBe(initial);
    const running = simulationReducer(initial, { type: "start" });
    expect(
      simulationReducer(running, {
        type: "move",
        targets: [{ vehicleId: "car3", x: 0, y: 0 }],
        reset: false,
      }),
    ).toBe(running);
  });
  it("无效 dt 不推进时间，长间隔受限", () => {
    const initial = simulationReducer(createSimulation(makeDraft(), 0), {
      type: "start",
    });
    for (const dt of [0, -1, NaN, Infinity])
      expect(simulationReducer(initial, { type: "tick", dt })).toBe(initial);
    expect(simulationReducer(initial, { type: "tick", dt: 10 }).elapsed).toBe(
      0.1,
    );
  });
  it("应用配置重新创建对应车辆，日志数量有界", () => {
    let state = simulationReducer(createSimulation(makeDraft(), 0), {
      type: "apply",
      config: makeDraft("rectangle"),
    });
    expect(state.bodies.map((b) => b.id)).toEqual([
      "car1",
      "car4",
      "car6",
      "car7",
    ]);
    for (let i = 0; i < 150; i++)
      state = simulationReducer(state, { type: "log", message: String(i) });
    expect(state.events).toHaveLength(80);
  });
});

describe("拓扑演示时间表", () => {
  it("边界时间切换，非循环模式保持最后阶段", () => {
    const draft = makeDraft("switching");
    expect(stageAt(draft, 1.99)).toBe(0);
    expect(stageAt(draft, 2)).toBe(1);
    expect(stageAt(draft, 100)).toBe(3);
    expect(topologyEdges(draft, 0)).toHaveLength(6);
    expect(topologyEdges(draft, 2)).toHaveLength(5);
    expect(topologyEdges(draft, 6)).toHaveLength(15);
  });
  it("循环模式回到首阶段，Bearing 使用固定连接", () => {
    expect(stageAt({ ...makeDraft("switching"), repeatPeriod: 8 }, 8)).toBe(0);
    expect(topologyEdges(makeDraft(), 100)).toHaveLength(3);
    expect(stageAt({ ...makeDraft("switching"), switching: false }, 100)).toBe(
      0,
    );
  });
});
