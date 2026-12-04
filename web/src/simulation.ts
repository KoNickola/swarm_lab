import { inArena } from "./coordinates";
import { seedBodies } from "./templates";
import type {
  ExperimentDraft,
  MotionTarget,
  Point,
  RigidBody,
  SimulationState,
  UiEvent,
} from "./types";

export type Action =
  | { type: "tick"; dt: number }
  | { type: "start" }
  | { type: "stop" }
  | { type: "estop" }
  | { type: "clear-estop" }
  | { type: "apply"; config: ExperimentDraft }
  | { type: "move"; targets: MotionTarget[]; reset: boolean }
  | { type: "clear-trails" }
  | { type: "log"; message: string; level?: UiEvent["level"] };

function log(
  state: SimulationState,
  message: string,
  level: UiEvent["level"] = "info",
): SimulationState {
  return {
    ...state,
    nextEventId: state.nextEventId + 1,
    events: [
      { id: state.nextEventId, time: state.clock, level, message },
      ...state.events,
    ].slice(0, 80),
  };
}
function stationary(bodies: RigidBody[]): RigidBody[] {
  return bodies.map((body) => ({ ...body, vx: 0, vy: 0 }));
}
function place(body: RigidBody, point: Point, dt: number): RigidBody {
  const vx = (point.x - body.x) / dt;
  const vy = (point.y - body.y) / dt;
  return {
    ...body,
    ...point,
    vx,
    vy,
    yaw: Math.hypot(vx, vy) > 0.001 ? Math.atan2(vy, vx) : body.yaw,
    trail: [...body.trail, { x: point.x, y: point.y }].slice(-400),
  };
}
export function createSimulation(
  config: ExperimentDraft,
  now = Date.now(),
): SimulationState {
  const bodies = seedBodies(config);
  return log(
    {
      config,
      bodies,
      mode: "idle",
      elapsed: 0,
      clock: now,
      origins: bodies.map(({ x, y }) => ({ x, y })),
      motion: null,
      events: [],
      nextEventId: 1,
    },
    "模拟环境已就绪，等待操作",
    "success",
  );
}

/** Advance only browser-local animation; no control or transport adapter is used. */
export function simulationReducer(
  state: SimulationState,
  action: Action,
): SimulationState {
  switch (action.type) {
    case "log":
      return log(state, action.message, action.level);
    case "clear-trails":
      return log(
        {
          ...state,
          bodies: state.bodies.map((body) => ({ ...body, trail: [] })),
        },
        "已清除地图轨迹",
      );
    case "estop":
      return log(
        {
          ...state,
          mode: "estop",
          motion: null,
          bodies: stationary(state.bodies),
        },
        "演示急停已锁定，所有动画停止",
        "warning",
      );
    case "clear-estop":
      return state.mode === "estop"
        ? log({ ...state, mode: "idle" }, "急停已解除，等待新任务")
        : state;
    case "stop":
      return state.mode === "estop"
        ? state
        : log(
            {
              ...state,
              mode: "idle",
              motion: null,
              bodies: stationary(state.bodies),
            },
            "已停止演示，车辆位置保留",
          );
    case "apply": {
      if (state.mode !== "idle") return state;
      const next = createSimulation(
        structuredClone(action.config),
        state.clock,
      );
      return log(
        { ...next, events: state.events, nextEventId: state.nextEventId },
        `已应用演示配置：${action.config.name}`,
        "success",
      );
    }
    case "start": {
      if (state.mode !== "idle") return state;
      return log(
        {
          ...state,
          mode: "running",
          elapsed: 0,
          origins: state.bodies.map(({ x, y }) => ({ x, y })),
        },
        "演示实验已启动 · 使用预设轨迹动画",
        "success",
      );
    }
    case "move": {
      if (state.mode !== "idle" || !action.targets.length) return state;
      const ids = action.targets.map((t) => t.vehicleId);
      if (
        new Set(ids).size !== ids.length ||
        action.targets.some(
          (t) => !inArena(t) || !state.bodies.some((b) => b.id === t.vehicleId),
        )
      )
        return state;
      const body = state.bodies.find((b) => b.id === ids[0])!;
      return log(
        {
          ...state,
          mode: action.reset ? "resetting" : "moving",
          bodies: stationary(state.bodies),
          motion: {
            targets: action.targets,
            index: 0,
            from: { x: body.x, y: body.y },
            progress: 0,
          },
        },
        action.reset
          ? `开始逐车复位演示，共 ${ids.length} 辆`
          : `${body.id} 开始点选移动演示`,
        "success",
      );
    }
    case "tick": {
      if (!Number.isFinite(action.dt) || action.dt <= 0) return state;
      const dt = Math.min(action.dt, 0.1);
      const next = { ...state, clock: state.clock + dt * 1000 };
      if (state.mode === "running") {
        const t = state.elapsed + dt;
        const amplitude = Math.min(0.18, state.config.speedLimit * 0.5);
        return {
          ...next,
          elapsed: t,
          bodies: state.bodies.map((body, i) => {
            const phase = i * 0.8;
            // A bounded offset keeps illustrative tracks inside the display arena.
            const origin = state.origins[i];
            return place(
              body,
              {
                x: Math.max(
                  -1.85,
                  Math.min(
                    1.85,
                    origin.x +
                      amplitude * (Math.sin(t * 0.7 + phase) - Math.sin(phase)),
                  ),
                ),
                y: Math.max(
                  -1.85,
                  Math.min(
                    1.85,
                    origin.y +
                      amplitude * (Math.cos(t * 0.7 + phase) - Math.cos(phase)),
                  ),
                ),
              },
              dt,
            );
          }),
        };
      }
      if (
        (state.mode !== "moving" && state.mode !== "resetting") ||
        !state.motion
      )
        return next;
      const motion = state.motion;
      const target = motion.targets[motion.index];
      const distance = Math.hypot(
        target.x - motion.from.x,
        target.y - motion.from.y,
      );
      const progress = Math.min(
        1,
        motion.progress +
          (dt * state.config.speedLimit) / Math.max(distance, 0.001),
      );
      const point = {
        x: motion.from.x + (target.x - motion.from.x) * progress,
        y: motion.from.y + (target.y - motion.from.y) * progress,
      };
      const bodies = state.bodies.map((body) =>
        body.id === target.vehicleId ? place(body, point, dt) : body,
      );
      if (progress < 1)
        return { ...next, bodies, motion: { ...motion, progress } };
      const arrived = log(
        { ...next, bodies: stationary(bodies) },
        `${target.vehicleId} 已到达演示目标`,
        "success",
      );
      if (motion.index + 1 === motion.targets.length)
        return log(
          { ...arrived, mode: "idle", motion: null },
          state.mode === "resetting"
            ? "全部车辆复位演示完成"
            : "点选移动演示完成",
          "success",
        );
      const nextBody = bodies.find(
        (body) => body.id === motion.targets[motion.index + 1].vehicleId,
      )!;
      return {
        ...arrived,
        motion: {
          ...motion,
          index: motion.index + 1,
          progress: 0,
          from: { x: nextBody.x, y: nextBody.y },
        },
      };
    }
  }
}
