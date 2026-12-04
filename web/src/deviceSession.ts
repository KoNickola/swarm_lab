import { useCallback, useEffect, useRef, useState } from "react";
import type {
  Algorithm,
  ExperimentDraft,
  Mode,
  MotionJob,
  RigidBody,
  UiEvent,
} from "./types";
import { COLORS } from "./templates";
import type { TaskFeedback } from "./taskMotion";
import type { ModeCoefficient, PythonCoefficient } from "./timeFunctions";

export interface RealConfig {
  [key: string]: unknown;
  name: string;
  algorithm: Algorithm;
  control_space: string;
  vehicles: {
    vehicle_id: string;
    address: string;
    role: RigidBody["role"];
    platform: string;
  }[];
  runtime: {
    control_hz: number;
    command_speed_limit_mps: number;
    mocap_prefix: string;
    udp_port: number;
    udp_timeout_s: number;
    duration_s: number | null;
    telemetry: Record<string, unknown>;
    [key: string]: unknown;
  };
  formation_control: {
    k_p: number;
    projection_k_p: number;
    [key: string]: unknown;
  };
  ground_vehicle_control: { controller_type: string; [key: string]: unknown };
  subspace_control: {
    k: number;
    modes?: number[][][] | number[][] | null;
    coefficients?: ModeCoefficient[] | PythonCoefficient;
    task_feedback?: TaskFeedback | null;
    [key: string]: unknown;
  };
  topology: {
    leader_mask?: boolean[];
    stages?: {
      start_s: number;
      active_edges: string[][];
      edge_overrides?: unknown[];
    }[];
    edges?: unknown[];
    repeat_period_s?: number | null;
    [key: string]: unknown;
  };
  leader_target_velocities: Record<string, unknown>;
}
export interface DeviceStatus {
  schemaVersion: 1;
  connected: boolean;
  armed: boolean;
  mode: Mode;
  configModule: string;
  config: RealConfig;
  revision: number;
  bodies: (RigidBody & {
    frameId: string;
    udpSent: boolean | null;
    tracked: boolean;
  })[];
  edges: [string, string][];
  stage: number | null;
  elapsed: number;
  motion: MotionJob | null;
  events: UiEvent[];
  fault: string;
  leaseOwner: string | null;
  monitorOnly: boolean;
  worldFrame: string;
  arenaLimit: number;
  mocapTimeoutS: number;
  leaseTimeoutS: number;
}
export interface CatalogEntry {
  module: string;
  name?: string;
  algorithm?: Algorithm;
  vehicleIds?: string[];
  error?: string;
}

/** Display-only summary; real commands always use the server's Python configuration. */
export function summarizeConfig(config: RealConfig): ExperimentDraft {
  return {
    name: config.name,
    template: "triangle",
    algorithm: config.algorithm,
    controlHz: config.runtime.control_hz,
    speedLimit: config.runtime.command_speed_limit_mps,
    spacing: 1,
    gain:
      config.algorithm === "subspace"
        ? config.subspace_control.k
        : config.algorithm === "bearing_projection"
          ? config.formation_control.projection_k_p
          : config.formation_control.k_p,
    freeX: 0,
    freeY: 0,
    biasX: 0,
    biasY: 0,
    switching: Boolean(config.topology.stages?.length),
    repeatPeriod: config.topology.repeat_period_s ?? null,
    stages: (config.topology.stages ?? []).map((stage, index) => ({
      name: `阶段 ${index + 1}`,
      startS: stage.start_s,
      pattern: "ring",
    })),
    vehicles: config.vehicles.map((vehicle) => ({
      id: vehicle.vehicle_id,
      address: vehicle.address,
      role: vehicle.role,
    })),
  };
}

async function jsonRequest<T>(url: string, init?: RequestInit): Promise<T> {
  const response = await fetch(url, {
    cache: "no-store",
    signal: AbortSignal.timeout(init?.method ? 14_000 : 4000),
    ...init,
  });
  const type = response.headers.get("content-type") ?? "";
  if (!type.includes("application/json"))
    throw new Error("本机接口未启动，请运行 python3 run_web_bridge.py");
  const result = await response.json();
  if (!response.ok)
    throw new Error(result.error ?? `接口错误 ${response.status}`);
  return result as T;
}

function decorateStatus(status: DeviceStatus): DeviceStatus {
  return {
    ...status,
    bodies: status.bodies.map((body, i) => ({
      ...body,
      color: COLORS[i % COLORS.length],
    })),
  };
}

export function useDeviceSession(enabled: boolean) {
  const [status, setStatus] = useState<DeviceStatus | null>(null);
  const [catalog, setCatalog] = useState<CatalogEntry[]>([]);
  const [error, setError] = useState("");
  const [available, setAvailable] = useState(false);
  const [pending, setPending] = useState(0);
  const [localEvents, setLocalEvents] = useState<UiEvent[]>([]);
  const client = useRef(crypto.randomUUID());
  const token = useRef("");
  const statusRef = useRef(status);
  statusRef.current = status;

  const headers = useCallback(
    () => ({
      "Content-Type": "application/json",
      "X-Swarm-Token": token.current,
      "X-Swarm-Client": client.current,
    }),
    [],
  );

  const command = useCallback(
    async (action: string, payload: Record<string, unknown> = {}) => {
      if (!token.current) {
        setError("实车接口尚未连接");
        return false;
      }
      setPending((n) => n + 1);
      try {
        const next = await jsonRequest<DeviceStatus>("/api/command", {
          method: "POST",
          headers: headers(),
          body: JSON.stringify({ action, ...payload }),
        });
        setStatus(decorateStatus(next));
        setError("");
        return true;
      } catch (error) {
        setError((error as Error).message);
        return false;
      } finally {
        setPending((n) => n - 1);
      }
    },
    [headers],
  );

  useEffect(() => {
    if (!enabled) return;
    let disposed = false;
    let timer: number;
    setAvailable(false);
    const poll = async () => {
      try {
        if (!token.current) {
          const session = await jsonRequest<{ token: string }>("/api/session");
          if (disposed) return;
          token.current = session.token;
          const list = await jsonRequest<{ configs: CatalogEntry[] }>(
            "/api/catalog",
          );
          if (disposed) return;
          setCatalog(list.configs);
        }
        const next = await jsonRequest<DeviceStatus>("/api/state");
        if (disposed) return;
        setStatus(decorateStatus(next));
        setAvailable(true);
      } catch (error) {
        if (disposed) return;
        setAvailable(false);
        token.current = "";
        setError(`设备接口断开：${(error as Error).message}`);
      }
      if (!disposed) timer = window.setTimeout(poll, 150);
    };
    void poll();
    const heartbeat = window.setInterval(() => {
      if (token.current && statusRef.current?.armed) {
        void jsonRequest("/api/heartbeat", {
          method: "POST",
          headers: headers(),
          body: "{}",
        }).catch(() => {});
      }
    }, 400);
    const stop = () => {
      if (token.current && statusRef.current?.armed) {
        void fetch("/api/command", {
          method: "POST",
          headers: headers(),
          body: JSON.stringify({ action: "stop" }),
          keepalive: true,
        }).catch(() => {});
      }
    };
    const visibility = () => {
      if (document.hidden) stop();
    };
    window.addEventListener("pagehide", stop);
    document.addEventListener("visibilitychange", visibility);
    return () => {
      disposed = true;
      window.clearTimeout(timer);
      window.clearInterval(heartbeat);
      window.removeEventListener("pagehide", stop);
      document.removeEventListener("visibilitychange", visibility);
      stop();
    };
  }, [enabled, headers]);

  const configure = async (module: string, config: RealConfig) => {
    setPending((n) => n + 1);
    try {
      const next = await jsonRequest<DeviceStatus>("/api/configure", {
        method: "POST",
        headers: headers(),
        body: JSON.stringify({ module, config }),
      });
      setStatus(decorateStatus(next));
      setError("");
      return true;
    } catch (error) {
      setError((error as Error).message);
      return false;
    } finally {
      setPending((n) => n - 1);
    }
  };
  const loadConfig = (module: string) =>
    jsonRequest<{ module: string; config: RealConfig }>(
      `/api/config?module=${encodeURIComponent(module)}`,
    );
  const log = (message: string, level: UiEvent["level"] = "info") =>
    setLocalEvents((old) =>
      [{ id: Date.now(), time: Date.now(), message, level }, ...old].slice(
        0,
        40,
      ),
    );
  const events = [...(status?.events ?? []), ...localEvents]
    .sort((a, b) => b.time - a.time)
    .slice(0, 80);
  return {
    status,
    catalog,
    error,
    setError,
    available,
    busy: pending > 0,
    command,
    configure,
    loadConfig,
    log,
    events,
    client: client.current,
  };
}

export type DeviceSession = ReturnType<typeof useDeviceSession>;
