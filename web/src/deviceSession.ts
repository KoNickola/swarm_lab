import { useCallback, useEffect, useRef, useState } from "react";
import type {
  Algorithm,
  ExperimentMode,
  Mode,
  MotionJob,
  Point,
  RigidBody,
  UiEvent,
} from "./types";
import { COLORS } from "./sceneTheme";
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
    mocap_prefix?: string;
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
    adjacency_matrix?: (number | boolean)[][];
    bearing_matrix?: number[][][];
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
type DeviceBody = RigidBody & {
  frameId: string;
  udpSent: boolean | null;
  tracked: boolean;
  velocityAvailable?: boolean;
  poseHz?: number | null;
};

export interface DeviceStatus {
  schemaVersion: 1;
  experimentMode: ExperimentMode;
  rosVersion?: 1 | 2;
  connected: boolean;
  armed: boolean;
  mode: Mode;
  configModule: string;
  config: RealConfig;
  revision: number;
  bodies: DeviceBody[];
  mocap?: { topicPrefix: string; rigidBodyIds: string[]; bodies: DeviceBody[] };
  edges: [string, string][];
  stage: number | null;
  formationPreview?: Record<string, Point> | null;
  elapsed: number;
  motion: MotionJob | null;
  events: UiEvent[];
  fault: string;
  leaseOwner: string | null;
  monitorOnly: boolean;
  simulationLeaderFollowing?: boolean;
  simulationLeaders?: Record<string, ModeCoefficient[] | null>;
  controlFeedbackProblem?: string;
  worldFrame: string;
  arenaLimit: number;
  arenaLimits?: Point;
  recordingId?: string | null;
  activeRecording?: { fileName: string; path: string; sampleHz: number } | null;
  recordingOptions?: {
    destinations: { id: string; path: string }[];
    defaultSampleHz: number;
    sampleRates: number[];
  };
  recordingStopping?: boolean;
  recordingError?: string;
  lastRecordingId?: string | null;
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

export async function jsonRequest<T>(url: string, init?: RequestInit): Promise<T> {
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
  const bodies = status.bodies.map((body, i) => ({
    ...body,
    color: COLORS[i % COLORS.length],
  }));
  return {
    ...status,
    bodies,
    mocap: status.mocap && {
      ...status.mocap,
      bodies: status.mocap.bodies.map((body, i) => ({
        ...body,
        color: bodies.find((participant) => participant.id === body.id)?.color
          ?? COLORS[i % COLORS.length],
      })),
    },
  };
}

export function useDeviceSession() {
  const [status, setStatus] = useState<DeviceStatus | null>(null);
  const [catalog, setCatalog] = useState<CatalogEntry[]>([]);
  const [error, setError] = useState("");
  const [available, setAvailable] = useState(false);
  const [pending, setPending] = useState(0);
  const [localEvents, setLocalEvents] = useState<UiEvent[]>([]);
  const client = useRef(crypto.randomUUID());
  const token = useRef("");
  const statusRef = useRef<DeviceStatus | null>(null);
  const pollEpoch = useRef(0);
  const experimentMode = status?.experimentMode ?? "numerical";

  const acceptStatus = useCallback((next: DeviceStatus) => {
    if (!["simulation", "numerical", "real"].includes(next.experimentMode)) {
      throw new Error("本机实验服务版本不匹配，请重启网页服务");
    }
    const decorated = decorateStatus(next);
    statusRef.current = decorated;
    setStatus(decorated);
  }, []);

  const headers = useCallback(
    (mode: ExperimentMode) => ({
      "Content-Type": "application/json",
      "X-Swarm-Token": token.current,
      "X-Swarm-Client": client.current,
      "X-Swarm-Mode": mode,
    }),
    [],
  );

  const command = useCallback(
    async (action: string, payload: Record<string, unknown> = {}) => {
      const stopping = action === "stop" || action === "estop";
      if (!token.current && !stopping) {
        setError("本机实验服务尚未连接");
        return false;
      }
      setPending((n) => n + 1);
      try {
        const mode = statusRef.current?.experimentMode ?? experimentMode;
        const requestHeaders = headers(mode);
        if (stopping && !requestHeaders["X-Swarm-Token"]) {
          const session = await jsonRequest<{ token: string }>("/api/session");
          requestHeaders["X-Swarm-Token"] = session.token;
        }
        const next = await jsonRequest<DeviceStatus>("/api/command", {
          method: "POST",
          headers: requestHeaders,
          body: JSON.stringify({ action, ...payload }),
        });
        pollEpoch.current += 1;
        acceptStatus(next);
        setError("");
        return true;
      } catch (error) {
        setError(stopping ? `停车请求失败：${(error as Error).message}` : (error as Error).message);
        return false;
      } finally {
        setPending((n) => n - 1);
      }
    },
    [acceptStatus, experimentMode, headers],
  );

  useEffect(() => {
    let disposed = false;
    let timer: number;
    setAvailable(false);
    const poll = async () => {
      try {
        if (!token.current) {
          const session = await jsonRequest<{ token: string }>("/api/session");
          if (disposed) return;
          const list = await jsonRequest<{ configs: CatalogEntry[] }>(
            "/api/catalog",
          );
          if (disposed) return;
          token.current = session.token;
          setCatalog(list.configs);
        }
        const epoch = pollEpoch.current;
        const next = await jsonRequest<DeviceStatus>("/api/state");
        if (disposed) return;
        if (epoch === pollEpoch.current) acceptStatus(next);
        setError((current) => current.startsWith("实验服务断开：") ? "" : current);
        setAvailable(true);
      } catch (error) {
        if (disposed) return;
        setAvailable(false);
        token.current = "";
        setError(`实验服务断开：${(error as Error).message}`);
      }
      if (!disposed) timer = window.setTimeout(poll, 150);
    };
    void poll();
    const heartbeat = window.setInterval(() => {
      const current = statusRef.current;
      if (token.current && current?.armed && current.leaseOwner === client.current) {
        void jsonRequest("/api/heartbeat", {
          method: "POST",
          headers: headers(current.experimentMode),
          body: "{}",
        }).catch(() => {});
      }
    }, 400);
    const stop = () => {
      const current = statusRef.current;
      if (token.current && current?.armed && current.leaseOwner === client.current) {
        void fetch("/api/command", {
          method: "POST",
          headers: headers(current.experimentMode),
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
  }, [acceptStatus, headers]);

  const configure = async (module: string, config: RealConfig) => {
    setPending((n) => n + 1);
    try {
      const next = await jsonRequest<DeviceStatus>("/api/configure", {
        method: "POST",
        headers: headers(experimentMode),
        body: JSON.stringify({ module, config }),
      });
      pollEpoch.current += 1;
      acceptStatus(next);
      setError("");
      return true;
    } catch (error) {
      setError((error as Error).message);
      return false;
    } finally {
      setPending((n) => n - 1);
    }
  };
  const saveConfig = async (module: string, config: RealConfig) => {
    setPending((n) => n + 1);
    try {
      await jsonRequest<DeviceStatus>("/api/config/save", {
        method: "POST",
        headers: headers(experimentMode),
        body: JSON.stringify({ module, config }),
      });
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
    available,
    busy: pending > 0,
    ownsControl: status?.leaseOwner === client.current,
    command,
    configure,
    saveConfig,
    loadConfig,
    log,
    events,
    client: client.current,
  };
}

export type DeviceSession = ReturnType<typeof useDeviceSession>;
