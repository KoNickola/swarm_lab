import {
  useEffect,
  useMemo,
  useReducer,
  useRef,
  useState,
  type ButtonHTMLAttributes,
  type CSSProperties,
} from "react";
import {
  Activity,
  ArrowRight,
  Box,
  Check,
  CheckCircle2,
  ChartLine,
  ChevronDown,
  CircleHelp,
  Crosshair,
  Download,
  FileJson,
  Focus,
  GitBranch,
  Grid3X3,
  Hexagon,
  Layers3,
  MapPin,
  Minus,
  MousePointer2,
  Navigation2,
  Network,
  PanelLeft,
  PanelRight,
  Play,
  Plus,
  Radio,
  RotateCcw,
  Save,
  Search,
  Settings2,
  ShieldAlert,
  Square,
  Target,
  Terminal,
  Trash2,
  Upload,
  X,
} from "lucide-react";
import MapView, { type MapHandle } from "./MapView";
import { createSimulation, simulationReducer, type Action } from "./simulation";
import DeviceConfigPanel from "./DeviceConfigPanel";
import { summarizeConfig, useDeviceSession } from "./deviceSession";
import {
  defaultBundle,
  loadBundle,
  parseBundle,
  presetMatches,
  saveBundle,
  validateDraft,
  validatePreset,
  validatePositionPreset,
} from "./storage";
import {
  makeDraft,
  PATTERN_LABELS,
  stageAt,
  TEMPLATE_INFO,
  topologyEdges,
} from "./templates";
import type {
  ExperimentDraft,
  InitialPosePreset,
  Layers,
  LocalBundle,
  MotionTarget,
  Pattern,
  TemplateId,
  SimulationState,
} from "./types";

const modeLabels = {
  idle: "待机就绪",
  running: "演示运行中",
  moving: "点选移动中",
  resetting: "逐车复位中",
  estop: "急停锁定",
  fault: "故障停车",
};
const fixed = (n: number, digits = 3) => n.toFixed(digits);
const elapsedLabel = (seconds: number) =>
  `${Math.floor(seconds / 60)
    .toString()
    .padStart(2, "0")}:${Math.floor(seconds % 60)
    .toString()
    .padStart(2, "0")}`;
const roleLabels = { leader: "LEADER", follower: "FOLLOWER", peer: "PEER" };

function IconButton({
  label,
  children,
  ...props
}: ButtonHTMLAttributes<HTMLButtonElement> & { label: string }) {
  return (
    <button
      type="button"
      {...props}
      className={`icon-button ${props.className ?? ""}`}
      aria-label={label}
      title={label}
    >
      {children}
    </button>
  );
}
function NumberField({
  label,
  value,
  onChange,
  unit,
  min,
  max,
  step = 0.1,
  disabled = false,
}: {
  label: string;
  value: number;
  onChange: (value: number) => void;
  unit?: string;
  min?: number;
  max?: number;
  step?: number;
  disabled?: boolean;
}) {
  return (
    <label className="field">
      <span>{label}</span>
      <div className="number-input">
        <input
          aria-label={label}
          type="number"
          value={value}
          min={min}
          max={max}
          step={step}
          disabled={disabled}
          onChange={(event) => onChange(Number(event.target.value))}
        />
        {unit && <small>{unit}</small>}
      </div>
    </label>
  );
}
function Toggle({
  label,
  checked,
  onChange,
  disabled = false,
}: {
  label: string;
  checked: boolean;
  onChange: (checked: boolean) => void;
  disabled?: boolean;
}) {
  return (
    <button
      type="button"
      role="switch"
      aria-checked={checked}
      aria-label={label}
      disabled={disabled}
      className={`toggle ${checked ? "on" : ""}`}
      onClick={() => onChange(!checked)}
    >
      <span />
    </button>
  );
}
function downloadBundle(bundle: LocalBundle) {
  const blob = new Blob([JSON.stringify(bundle, null, 2)], {
    type: "application/json",
  });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = "swarm-lab-ui.json";
  anchor.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

export default function App() {
  const [initial] = useState(() => {
    try {
      return loadBundle(window.localStorage);
    } catch {
      return {
        bundle: defaultBundle(),
        error: "浏览器存储不可用，可通过 JSON 导出配置",
      };
    }
  });
  const [draft, setDraft] = useState(initial.bundle.draft);
  const [demoPresets, setDemoPresets] = useState(initial.bundle.presets);
  const [realPresets, setRealPresets] = useState<InitialPosePreset[]>(() => {
    try {
      const value = JSON.parse(
        localStorage.getItem("swarm-lab-real-presets:v1") ?? "[]",
      );
      if (!Array.isArray(value)) return [];
      value.forEach((item: unknown) => validatePositionPreset(item, 20));
      return value;
    } catch {
      return [];
    }
  });
  const [realMode, setRealMode] = useState(false);
  const device = useDeviceSession(realMode);
  const presets = realMode ? realPresets : demoPresets;
  const setPresets = realMode ? setRealPresets : setDemoPresets;
  const [presetId, setPresetId] = useState(initial.bundle.selectedPresetId);
  const [simulationState, simulationDispatch] = useReducer(
    simulationReducer,
    initial.bundle.draft,
    (config) => createSimulation(config),
  );
  const state: SimulationState = realMode
    ? {
        ...simulationState,
        config: device.status
          ? summarizeConfig(device.status.config)
          : simulationState.config,
        bodies: device.status
          ? device.status.bodies.map((body) => ({
              ...body,
              online: body.online && device.available,
            }))
          : simulationState.bodies.map((body) => ({
              ...body,
              online: false,
              trail: [],
            })),
        mode: device.status?.mode ?? "idle",
        elapsed: device.status?.elapsed ?? 0,
        motion: device.status?.motion ?? null,
        events: device.events,
      }
    : simulationState;
  const dispatch = (action: Action) => {
    if (!realMode) {
      simulationDispatch(action);
      return;
    }
    if (action.type === "log") {
      device.log(action.message, action.level);
      return;
    }
    if (action.type === "move") {
      void device.command(action.reset ? "reset" : "move", {
        targets: action.targets.map(({ vehicleId, x, y }) => ({
          vehicleId,
          x,
          y,
        })),
        frame: device.status?.worldFrame ?? "world",
      });
    } else if (
      ["start", "stop", "estop", "clear-estop", "clear-trails"].includes(
        action.type,
      )
    ) {
      void device.command(action.type);
    }
  };
  const [selectedId, setSelectedId] = useState(state.bodies[0].id);
  const [view, setView] = useState<"2d" | "3d">("2d");
  const [layers, setLayers] = useState<Layers>({
    trails: true,
    topology: true,
    obstacles: true,
    labels: true,
  });
  const [layersOpen, setLayersOpen] = useState(false);
  const [panelTab, setPanelTab] = useState<"config" | "presets">("config");
  const [configTab, setConfigTab] = useState<"parameters" | "topology">(
    "parameters",
  );
  const [leftOpen, setLeftOpen] = useState(() => window.innerWidth > 1100);
  const [rightOpen, setRightOpen] = useState(() => window.innerWidth > 1100);
  const [query, setQuery] = useState("");
  const [pickMode, setPickMode] = useState(false);
  const [target, setTarget] = useState<MotionTarget | null>(null);
  const [presetPreview, setPresetPreview] = useState(false);
  const [notice, setNotice] = useState(initial.error ?? "");
  const [helpOpen, setHelpOpen] = useState(false);
  const [eventsExpanded, setEventsExpanded] = useState(false);
  const fileInput = useRef<HTMLInputElement>(null);
  const map = useRef<MapHandle>(null);
  const eventPanel = useRef<HTMLDivElement>(null);
  const idle = state.mode === "idle";
  const body = state.bodies.find((b) => b.id === selectedId) ?? state.bodies[0];
  const compatiblePresets = presets.filter((p) =>
    presetMatches(
      p,
      state.bodies.map((b) => b.id),
    ),
  );
  const preset =
    compatiblePresets.find((p) => p.id === presetId) ?? compatiblePresets[0];
  const edges = useMemo(
    () =>
      realMode
        ? (device.status?.edges ?? [])
        : topologyEdges(state.config, state.elapsed),
    [realMode, device.status?.edges, state.config, state.elapsed],
  );
  const stage = realMode
    ? (device.status?.stage ?? -1)
    : stageAt(state.config, state.elapsed);
  const dirty =
    !realMode && JSON.stringify(draft) !== JSON.stringify(state.config);
  const canMove =
    idle &&
    (!realMode ||
      Boolean(
        device.available &&
        device.status?.armed &&
        device.status.leaseOwner === device.client &&
        !device.busy,
      ));
  const bundle = (): LocalBundle => ({
    version: 1,
    draft,
    presets,
    selectedPresetId: preset?.id ?? "",
  });

  useEffect(() => {
    if (realMode) return;
    let previous = performance.now();
    const interval = window.setInterval(() => {
      const now = performance.now();
      simulationDispatch({ type: "tick", dt: (now - previous) / 1000 });
      previous = now;
    }, 50);
    return () => window.clearInterval(interval);
  }, [realMode]);
  useEffect(() => {
    const media = window.matchMedia("(max-width: 1100px)");
    const change = () => {
      setLeftOpen(!media.matches);
      setRightOpen(!media.matches);
    };
    media.addEventListener("change", change);
    return () => media.removeEventListener("change", change);
  }, []);
  useEffect(() => {
    const key = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        dispatch({ type: "stop" });
        setPickMode(false);
        setTarget(null);
        setHelpOpen(false);
      }
    };
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [realMode, device.command]);
  useEffect(() => {
    if (state.mode !== "idle") setPickMode(false);
  }, [state.mode]);

  const log = (
    message: string,
    level: "info" | "success" | "warning" = "info",
  ) => dispatch({ type: "log", message, level });
  const update = <K extends keyof ExperimentDraft>(
    key: K,
    value: ExperimentDraft[K],
  ) => setDraft((old) => ({ ...old, [key]: value }));
  const save = (next = bundle()) => {
    try {
      if (realMode) {
        next.presets.forEach((preset) =>
          validatePositionPreset(preset, device.status?.arenaLimit ?? 2),
        );
        localStorage.setItem(
          "swarm-lab-real-presets:v1",
          JSON.stringify(next.presets),
        );
        setNotice("");
        device.log("真实初始位置方案已保存到浏览器", "success");
        return true;
      }
      saveBundle(window.localStorage, next);
      setNotice("");
      log("配置与初始位置方案已保存到浏览器", "success");
      return true;
    } catch (error) {
      setNotice((error as Error).message);
      log((error as Error).message, "warning");
      return false;
    }
  };
  const apply = () => {
    try {
      validateDraft(draft);
      dispatch({ type: "apply", config: draft });
      setTarget(null);
      setNotice("");
    } catch (error) {
      setNotice((error as Error).message);
    }
  };
  const selectTemplate = (template: TemplateId) => {
    const config = makeDraft(template);
    setDraft(config);
    dispatch({ type: "apply", config });
    setSelectedId(config.vehicles[0].id);
    setTarget(null);
    setPresetId(
      compatiblePresets.find((p) =>
        presetMatches(
          p,
          config.vehicles.map((v) => v.id),
        ),
      )?.id ?? `initial-${template}`,
    );
    setPresetPreview(false);
    setNotice("");
  };
  const selectBody = (id: string) => {
    setSelectedId(id);
    setTarget(null);
  };
  const chooseTarget = (x: number, y: number) => {
    if (!idle) return;
    if (realMode && !body.online) {
      setNotice("所选车辆的动捕数据未就绪");
      return;
    }
    setTarget({ vehicleId: body.id, x, y });
    log(`${body.id} 目标已选定：(${fixed(x, 2)}, ${fixed(y, 2)}) m`);
  };
  const capture = () => {
    if (
      realMode &&
      (!device.available ||
        !state.bodies.every((body) => body.online) ||
        device.status?.bodies.some(
          (body) => body.frameId.replace(/^\//, "") !== "world",
        ))
    ) {
      setNotice("采集需要全部车辆的有效 world 坐标系动捕数据");
      return;
    }
    const next: InitialPosePreset = {
      id: `preset-${Date.now()}`,
      name: `自定义初始位置 ${compatiblePresets.length + 1}`,
      frame: "world",
      positions: state.bodies.map((b) => ({
        vehicleId: b.id,
        x: Number(fixed(b.x)),
        y: Number(fixed(b.y)),
        yaw: b.yaw,
      })),
    };
    setPresets((old) => [...old, next]);
    setPresetId(next.id);
    setPresetPreview(true);
    log(
      realMode
        ? "已采集当前动捕位置；点击保存方案后保留至下次访问"
        : "已采集当前模拟位置；点击保存方案后保留至下次访问",
    );
  };
  const editPreset = (change: Partial<InitialPosePreset>) => {
    if (preset)
      setPresets((old) =>
        old.map((p) => (p.id === preset.id ? { ...p, ...change } : p)),
      );
  };
  const reset = () => {
    if (!preset) return;
    try {
      if (realMode)
        validatePositionPreset(preset, device.status?.arenaLimit ?? 2);
      else validatePreset(preset);
      if (realMode && device.status?.worldFrame !== preset.frame)
        throw new Error("方案坐标系与动捕世界坐标系不一致");
      dispatch({
        type: "move",
        targets: state.bodies.map((b) => ({
          ...preset.positions.find((p) => p.vehicleId === b.id)!,
          vehicleId: b.id,
        })),
        reset: true,
      });
      setTarget(null);
      setPresetPreview(true);
    } catch (error) {
      setNotice((error as Error).message);
    }
  };
  const switchSource = async (live: boolean) => {
    if (live === realMode) return;
    if (realMode) {
      if (!device.available && device.status?.armed) {
        device.setError("接口离线，无法确认停车状态；请先恢复连接");
        return;
      }
      if (device.available && !(await device.command("disconnect"))) return;
    } else simulationDispatch({ type: "stop" });
    setRealMode(live);
    setPickMode(false);
    setTarget(null);
    setPresetPreview(false);
    setNotice("");
  };
  const importFile = async (file: File | undefined) => {
    if (!file || !idle) return;
    try {
      if (file.size > 500_000) throw new Error("配置文件超过 500 KB");
      const next = parseBundle(await file.text());
      setDraft(next.draft);
      setPresets(next.presets);
      setPresetId(next.selectedPresetId);
      dispatch({ type: "apply", config: next.draft });
      setSelectedId(next.draft.vehicles[0].id);
      setTarget(null);
      setPresetPreview(false);
      save(next);
      log(`已导入配置：${next.draft.name}`, "success");
    } catch (error) {
      setNotice(`导入失败：${(error as Error).message}`);
      log("JSON 配置导入失败，当前配置保留", "warning");
    }
    if (fileInput.current) fileInput.current.value = "";
  };

  return (
    <div className="app-shell">
      <aside className="navigation-rail" aria-label="主导航">
        <div className="rail-logo">
          <Hexagon />
          <span />
        </div>
        <div className="rail-items">
          <IconButton
            label="实验工作台"
            aria-current="page"
            className="rail-active"
            onClick={() => {
              setPanelTab("config");
              setRightOpen(true);
            }}
          >
            <Grid3X3 />
            <span>实验工作台</span>
          </IconButton>
          <IconButton label="实验数据分析（暂未开放）" disabled>
            <ChartLine />
            <span>数据分析</span>
          </IconButton>
        </div>
        <div className="rail-bottom">
          <IconButton label="使用说明" onClick={() => setHelpOpen(true)}>
            <CircleHelp />
          </IconButton>
          <div className="avatar">K</div>
        </div>
      </aside>

      <div className="main-shell">
        <header className="topbar">
          <a className="brand" href="#">
            <span>
              SWARM<span className="brand-slash"> / </span>LAB
            </span>
            <small>EXPERIMENT WORKSPACE</small>
          </a>
          <div className="topbar-divider" />
          <span className="breadcrumb">
            工作空间 <ChevronDown size={12} /> <span>/</span> 实验控制台
          </span>
          <div className="topbar-right">
            <span className="demo-badge">
              <i />
              {realMode ? "实车模式" : "演示模式"}
            </span>
            <span className="connection-label">
              <Radio size={13} />{" "}
              {realMode
                ? device.available
                  ? device.status?.connected
                    ? "ROS 已连接"
                    : "ROS 未连接"
                  : "服务未连接"
                : "未连接设备"}
            </span>
            <div className="topbar-divider" />
            <span className="version">UI v0.1</span>
          </div>
        </header>

        <section className="page-heading">
          <div>
            <div className="eyebrow">EXPERIMENT CONTROL</div>
            <h1>
              实验工作台
              <span className="heading-dot" />
            </h1>
            <p>观察群体状态，配置下一次实验。</p>
          </div>
          <div className="heading-actions">
            <span
              className={`runtime-status ${state.mode === "estop" ? "danger" : ""}`}
            >
              <i className={idle ? "" : "pulse"} />
              {realMode && state.mode === "running"
                ? "实车运行中"
                : modeLabels[state.mode]}
            </span>
            <button
              className="button secondary stop-button"
              onClick={() => {
                dispatch({ type: "stop" });
                setTarget(null);
                setPickMode(false);
              }}
              disabled={!realMode && (idle || state.mode === "estop")}
            >
              <Square size={13} />
              停止
            </button>
            <button
              className="button primary"
              data-testid="start-demo"
              disabled={!canMove || dirty}
              onClick={() => {
                dispatch({ type: "start" });
                setTarget(null);
              }}
            >
              <Play size={14} fill="currentColor" />
              {realMode ? "启动实车实验" : "启动演示"}
            </button>
            <button
              className={`button emergency ${state.mode === "estop" ? "latched" : ""}`}
              onClick={() => {
                dispatch({
                  type: state.mode === "estop" ? "clear-estop" : "estop",
                });
                setTarget(null);
              }}
            >
              <ShieldAlert size={16} />
              {state.mode === "estop" ? "解除急停" : "急停"}
            </button>
          </div>
        </section>

        <div className="source-toolbar">
          <div className="segmented" role="group" aria-label="数据来源">
            <button
              aria-pressed={!realMode}
              className={!realMode ? "active" : ""}
              disabled={device.busy}
              onClick={() => void switchSource(false)}
            >
              演示模式
            </button>
            <button
              aria-pressed={realMode}
              className={realMode ? "active" : ""}
              disabled={device.busy}
              onClick={() => void switchSource(true)}
            >
              真实设备
            </button>
          </div>
          <span>
            {realMode
              ? "ROS1 / VRPN → 原有算法与底盘控制器 → UDP"
              : "模拟数据 · 无设备连接"}
          </span>
        </div>
        {realMode && (device.error || device.status?.fault) && (
          <div className="notice" role="alert">
            <ShieldAlert size={15} />
            <span>{device.error || device.status?.fault}</span>
          </div>
        )}
        {notice && (
          <div className="notice" role="alert">
            <ShieldAlert size={15} />
            <span>{notice}</span>
            <IconButton label="关闭提示" onClick={() => setNotice("")}>
              <X size={14} />
            </IconButton>
          </div>
        )}
        {state.mode === "estop" && (
          <div className="estop-banner" role="status">
            <ShieldAlert size={16} />
            {realMode
              ? "软件急停已锁定，已请求停车并撤销控制授权。解除后不会自动恢复任务。"
              : "演示急停已锁定，所有运动动画已停止。解除后需手动启动新任务。"}
          </div>
        )}

        <div className="mobile-toolbar">
          <button
            className="button secondary"
            onClick={() => setLeftOpen(!leftOpen)}
          >
            <PanelLeft size={15} />
            刚体列表
          </button>
          <span>
            {realMode ? "真实设备 · 本机服务" : "模拟数据 · 本地运行"}
          </span>
          <button
            className="button secondary"
            onClick={() => setRightOpen(!rightOpen)}
          >
            <PanelRight size={15} />
            配置面板
          </button>
        </div>

        <main
          className={`lab-layout ${leftOpen ? "" : "left-closed"} ${rightOpen ? "" : "right-closed"}`}
        >
          <aside
            className={`bodies-sidebar panel ${leftOpen ? "is-open" : ""}`}
          >
            <div className="panel-header">
              <h2>
                <Box size={16} />
                刚体设备{" "}
                <span className="count-badge">{state.bodies.length}</span>
              </h2>
              <IconButton
                label="收起刚体列表"
                onClick={() => setLeftOpen(false)}
              >
                <PanelLeft size={15} />
              </IconButton>
            </div>
            <div className="body-source">
              <span>
                <i />
                {realMode ? "ROS / VRPN 状态源" : "模拟状态源"}
              </span>
              <span className="mono">{realMode ? "实时" : "20 Hz"}</span>
            </div>
            <label className="search-box">
              <Search size={14} />
              <input
                aria-label="搜索刚体"
                placeholder="搜索刚体名称…"
                value={query}
                onChange={(e) => setQuery(e.target.value)}
              />
              <span>⌕</span>
            </label>
            <div className="body-list">
              {state.bodies
                .filter((b) => b.id.toLowerCase().includes(query.toLowerCase()))
                .map((b, index) => (
                  <button
                    key={b.id}
                    className={`body-card ${body.id === b.id ? "active" : ""}`}
                    style={{ "--body-color": b.color } as CSSProperties}
                    onClick={() => selectBody(b.id)}
                    aria-pressed={body.id === b.id}
                  >
                    <div className="body-card-top">
                      <span className="body-glyph">
                        <Navigation2
                          size={16}
                          style={{
                            transform: `rotate(${45 - (b.yaw * 180) / Math.PI}deg)`,
                          }}
                        />
                      </span>
                      <strong>{b.id}</strong>
                      <span className="role-tag">{roleLabels[b.role]}</span>
                      <i
                        className={`online-dot ${!b.online ? "offline" : ""}`}
                        title={b.online ? "动捕在线" : "动捕未就绪"}
                      />
                    </div>
                    <div className="body-coordinates">
                      <span>
                        <small>X</small>
                        {realMode && !b.online ? "—" : fixed(b.x)}
                      </span>
                      <span>
                        <small>Y</small>
                        {realMode && !b.online ? "—" : fixed(b.y)}
                      </span>
                      <span>
                        <small>Z</small>
                        {realMode && !b.online ? "—" : fixed(b.z)}
                      </span>
                    </div>
                    {realMode && (
                      <div
                        className={`body-availability ${!b.online ? "offline" : ""}`}
                      >
                        {b.online ? "动捕在线" : "动捕未就绪"}
                      </div>
                    )}
                    <div className="body-card-bottom">
                      <span>
                        θ{" "}
                        <b>
                          {realMode && !b.online
                            ? "—"
                            : fixed((b.yaw * 180) / Math.PI, 1)}
                          °
                        </b>
                      </span>
                      <span>
                        <i
                          style={{
                            transform: `scaleX(${Math.min(1, Math.hypot(b.vx, b.vy) / 0.3)})`,
                          }}
                        />
                        <b>
                          {realMode && !b.online
                            ? "—"
                            : fixed(Math.hypot(b.vx, b.vy), 2)}
                        </b>{" "}
                        m/s
                      </span>
                    </div>
                    <span className="body-index">0{index + 1}</span>
                  </button>
                ))}
              {!state.bodies.some((b) =>
                b.id.toLowerCase().includes(query.toLowerCase()),
              ) && <div className="empty-state">没有匹配的刚体</div>}
            </div>
            <div className="sidebar-bottom">
              <div className="source-illustration">
                <Network size={27} />
                <div>
                  <strong>
                    {realMode ? "真实状态监测" : "数据源独立运行"}
                  </strong>
                  <span>
                    {realMode
                      ? "位置和速度数据均有效且未超时，才显示为在线。"
                      : "全部状态由浏览器模拟生成"}
                  </span>
                </div>
                <span className="source-badge">MOCK</span>
              </div>
              <div className="sidebar-info">
                <span>坐标系</span>
                <b>
                  {realMode ? (device.status?.worldFrame ?? "world") : "world"}
                </b>
                <span>位置单位</span>
                <b>m</b>
                <span>设备连接</span>
                <b className="muted">
                  {realMode
                    ? device.status?.armed
                      ? "已授权控制"
                      : "未授权控制"
                    : "未接入"}
                </b>
              </div>
            </div>
          </aside>

          <section className="center-column">
            <section className="map-panel panel">
              <div className="map-toolbar">
                <div className="map-title">
                  <h2>
                    <CompassIcon />
                    空间视图
                  </h2>
                  <span className="map-dimension">
                    {view === "2d" ? "PLANAR XY" : "SPATIAL XYZ"}
                  </span>
                </div>
                <div className="map-toolbar-actions">
                  {!leftOpen && (
                    <IconButton
                      label="展开刚体列表"
                      onClick={() => setLeftOpen(true)}
                    >
                      <PanelLeft size={15} />
                    </IconButton>
                  )}
                  <div
                    className="segmented view-switch"
                    role="group"
                    aria-label="地图维度"
                  >
                    <button
                      className={view === "2d" ? "active" : ""}
                      onClick={() => setView("2d")}
                    >
                      2D
                    </button>
                    <button
                      className={view === "3d" ? "active" : ""}
                      onClick={() => setView("3d")}
                    >
                      3D
                    </button>
                  </div>
                  <div className="layer-control">
                    <IconButton
                      label="地图图层"
                      className={layersOpen ? "selected" : ""}
                      onClick={() => setLayersOpen(!layersOpen)}
                    >
                      <Layers3 size={16} />
                    </IconButton>
                    {layersOpen && (
                      <div className="layer-popover">
                        {(
                          [
                            ["trails", "运动轨迹"],
                            ["topology", "拓扑连线"],
                            ["obstacles", "示例障碍物"],
                            ["labels", "刚体标签"],
                          ] as const
                        ).map(([key, label]) => (
                          <label key={key}>
                            <input
                              type="checkbox"
                              checked={layers[key]}
                              onChange={(event) =>
                                setLayers((old) => ({
                                  ...old,
                                  [key]: event.target.checked,
                                }))
                              }
                            />
                            {label}
                          </label>
                        ))}
                      </div>
                    )}
                  </div>
                  {!rightOpen && (
                    <IconButton
                      label="展开配置面板"
                      onClick={() => setRightOpen(true)}
                    >
                      <PanelRight size={15} />
                    </IconButton>
                  )}
                </div>
              </div>
              <div
                className="map-stage"
                onContextMenu={(event) => event.preventDefault()}
              >
                <MapView
                  ref={map}
                  bodies={
                    realMode
                      ? state.bodies.filter((body) => body.online)
                      : state.bodies
                  }
                  selectedId={body.id}
                  view={view}
                  layers={layers}
                  edges={edges.filter(
                    ([a, b]) =>
                      !realMode ||
                      (state.bodies.some(
                        (body) => body.id === a && body.online,
                      ) &&
                        state.bodies.some(
                          (body) => body.id === b && body.online,
                        )),
                  )}
                  arenaLimit={realMode ? (device.status?.arenaLimit ?? 2) : 2}
                  staticObstacles={
                    realMode
                      ? ((device.status?.config.static_obstacles as {
                          x: number;
                          y: number;
                          radius_m: number;
                        }[]) ?? [])
                      : undefined
                  }
                  target={target}
                  preset={presetPreview ? preset : undefined}
                  pickMode={pickMode && idle}
                  onSelect={selectBody}
                  onTarget={chooseTarget}
                />
                <div className="map-scene-label">
                  <span className="scene-live">
                    <i />
                    {realMode ? "动捕场景" : "模拟场景"}
                  </span>
                  <span>WORLD FRAME</span>
                </div>
                <div className="map-coordinate-label">
                  <span>
                    X <i /> Y <i /> Z
                  </span>
                  <small>
                    场地{" "}
                    {realMode
                      ? ((device.status?.arenaLimit ?? 2) * 2).toFixed(1)
                      : "4.0"}{" "}
                    ×{" "}
                    {realMode
                      ? ((device.status?.arenaLimit ?? 2) * 2).toFixed(1)
                      : "4.0"}{" "}
                    m
                  </small>
                </div>
                <div className="map-tools">
                  <IconButton
                    label="放大地图"
                    onClick={() => map.current?.zoom(1.2)}
                  >
                    <Plus size={16} />
                  </IconButton>
                  <IconButton
                    label="缩小地图"
                    onClick={() => map.current?.zoom(1 / 1.2)}
                  >
                    <Minus size={16} />
                  </IconButton>
                  <span />
                  <IconButton
                    label="重置地图视角"
                    onClick={() => map.current?.fit()}
                  >
                    <Focus size={16} />
                  </IconButton>
                  <IconButton
                    label="清除轨迹"
                    onClick={() => dispatch({ type: "clear-trails" })}
                  >
                    <Trash2 size={15} />
                  </IconButton>
                </div>
                <div className="axis-widget">
                  <div className="axis-y">Y</div>
                  <div className="axis-origin" />
                  <div className="axis-x">X</div>
                  <span>Z ↑</span>
                </div>
                {pickMode && (
                  <div className="map-pick-hint">
                    <Crosshair size={14} />
                    点击场地，为 {body.id} 选择目标点
                  </div>
                )}
                {presetPreview && (
                  <div className="preset-preview-badge">
                    <MapPin size={12} />
                    初始位置预览
                  </div>
                )}
              </div>
              <div className="map-footer">
                <span>
                  <MousePointer2 size={12} />
                  {view === "2d"
                    ? "左键拖动平移 · 滚轮缩放"
                    : "左键旋转 · Shift＋左键平移 · 滚轮缩放"}
                </span>
                <span>
                  <i className="legend-edge" />
                  拓扑连接
                  <i className="legend-trail" />
                  运动轨迹
                </span>
              </div>
              <div className={`target-toolbar ${target ? "has-target" : ""}`}>
                <div>
                  <Target size={17} />
                  <div>
                    <strong>
                      {target
                        ? `${target.vehicleId} → (${fixed(target.x, 2)}, ${fixed(target.y, 2)}) m`
                        : "地图点选移动"}
                    </strong>
                    <span>
                      {target
                        ? realMode
                          ? "位置反馈闭环 · 沿用现有避障配置，无路径规划"
                          : "示意直线路径 · 仅播放运动动画"
                        : "选中刚体，在场地内设置目标位置"}
                    </span>
                  </div>
                </div>
                <div>
                  {target && (
                    <IconButton
                      label="清除目标"
                      disabled={!idle}
                      onClick={() => setTarget(null)}
                    >
                      <X size={14} />
                    </IconButton>
                  )}
                  <button
                    className={`button secondary small ${pickMode ? "active-outline" : ""}`}
                    aria-pressed={pickMode}
                    disabled={!idle}
                    onClick={() => setPickMode(!pickMode)}
                  >
                    <Crosshair size={13} />
                    {pickMode ? "退出选点" : "选择目标"}
                  </button>
                  {target && (
                    <button
                      className="button primary small"
                      disabled={!canMove}
                      onClick={() =>
                        dispatch({
                          type: "move",
                          targets: [target],
                          reset: false,
                        })
                      }
                    >
                      <Play size={12} />
                      {realMode ? "执行实车移动" : "执行演示"}
                    </button>
                  )}
                </div>
              </div>
              {state.motion && (
                <div className="motion-progress" role="status">
                  <span>
                    {state.mode === "resetting" ? "逐车复位" : "点选移动"} ·{" "}
                    {state.motion.targets[state.motion.index].vehicleId}
                  </span>
                  <div>
                    <i
                      style={{
                        transform: `scaleX(${(state.motion.index + state.motion.progress) / state.motion.targets.length})`,
                      }}
                    />
                  </div>
                  <b>
                    {state.motion.index}/{state.motion.targets.length}
                  </b>
                </div>
              )}
            </section>

            <div className="telemetry-grid">
              <section className="panel telemetry-panel">
                <div className="compact-heading">
                  <h2>
                    <Activity size={14} />
                    状态遥测{" "}
                    <span
                      className="selected-body-tag"
                      style={{ color: body.color }}
                    >
                      {body.id}
                    </span>
                  </h2>
                  <span className="tiny-tag">
                    {realMode ? "实时动捕" : "模拟数据"}
                  </span>
                </div>
                <div className="telemetry-values">
                  <div>
                    <span>平面速度</span>
                    <strong>
                      {realMode && !body.online
                        ? "—"
                        : fixed(Math.hypot(body.vx, body.vy), 3)}
                      <small>m/s</small>
                    </strong>
                    {!realMode && (
                      <svg
                        viewBox="0 0 140 22"
                        preserveAspectRatio="none"
                        className="sparkline"
                        aria-hidden="true"
                      >
                        <path
                          d={
                            body.trail.length > 1
                              ? body.trail
                                  .slice(-45)
                                  .map(
                                    (p, i) =>
                                      `${i ? "L" : "M"}${(i * 140) / Math.max(1, Math.min(body.trail.length, 45) - 1)} ${11 - Math.sin(p.x * 4 + p.y * 3) * 8}`,
                                  )
                                  .join(" ")
                              : "M0 18H140"
                          }
                          fill="none"
                          stroke={body.color}
                          strokeWidth="1.3"
                        />
                      </svg>
                    )}
                  </div>
                  <div>
                    <span>航向角</span>
                    <strong>
                      {realMode && !body.online
                        ? "—"
                        : fixed((body.yaw * 180) / Math.PI, 1)}
                      <small>deg</small>
                    </strong>
                    <span className="telemetry-secondary">世界坐标系</span>
                  </div>
                  <div>
                    <span>实验计时</span>
                    <strong>{elapsedLabel(state.elapsed)}</strong>
                    <span className="telemetry-secondary">
                      {realMode
                        ? `控制 ${state.config.controlHz} Hz`
                        : "演示刷新 20 Hz"}
                    </span>
                  </div>
                </div>
              </section>
              <section className="panel topology-card">
                <div className="compact-heading">
                  <h2>
                    <GitBranch size={14} />
                    拓扑状态
                  </h2>
                  <span className="tiny-tag">{edges.length} EDGES</span>
                </div>
                <div className="topology-overview">
                  <svg viewBox="0 0 110 72" aria-label="当前拓扑示意图">
                    {edges.map(([a, b]) => {
                      const i = state.bodies.findIndex((v) => v.id === a),
                        j = state.bodies.findIndex((v) => v.id === b);
                      const pos = (n: number) => [
                        55 +
                          Math.cos(
                            (n / state.bodies.length) * Math.PI * 2 -
                              Math.PI / 2,
                          ) *
                            34,
                        37 +
                          Math.sin(
                            (n / state.bodies.length) * Math.PI * 2 -
                              Math.PI / 2,
                          ) *
                            26,
                      ];
                      const p = pos(i),
                        q = pos(j);
                      return (
                        <line
                          key={a + b}
                          x1={p[0]}
                          y1={p[1]}
                          x2={q[0]}
                          y2={q[1]}
                          stroke="var(--color-map-topology)"
                          strokeWidth="1"
                        />
                      );
                    })}
                    {state.bodies.map((b, i) => (
                      <circle
                        key={b.id}
                        cx={
                          55 +
                          Math.cos(
                            (i / state.bodies.length) * Math.PI * 2 -
                              Math.PI / 2,
                          ) *
                            34
                        }
                        cy={
                          37 +
                          Math.sin(
                            (i / state.bodies.length) * Math.PI * 2 -
                              Math.PI / 2,
                          ) *
                            26
                        }
                        r="4"
                        fill={b.color}
                        stroke="var(--color-paper-2)"
                        strokeWidth="2"
                      />
                    ))}
                  </svg>
                  <div>
                    <strong>
                      {realMode && ["moving", "resetting"].includes(state.mode)
                        ? "位置闭环任务"
                        : state.config.algorithm === "subspace" &&
                            state.config.switching
                          ? (state.config.stages[stage]?.name ?? "阶段待启动")
                          : "固定连接网络"}
                    </strong>
                    <span>
                      {realMode && ["moving", "resetting"].includes(state.mode)
                        ? "编队拓扑暂停"
                        : state.config.switching &&
                            state.config.algorithm === "subspace"
                          ? stage < 0
                            ? "等待首个有效控制周期"
                            : `阶段 ${stage + 1} / ${state.config.stages.length}`
                          : `${state.bodies.length} 个节点 · ${edges.length} 条边`}
                    </span>
                    <small>
                      {state.config.algorithm
                        .toUpperCase()
                        .replaceAll("_", " ")}
                    </small>
                  </div>
                </div>
              </section>
            </div>

            <section ref={eventPanel} className="panel event-panel">
              <div className="compact-heading">
                <h2>
                  <Terminal size={14} />
                  操作记录{" "}
                  <span className="event-count">{state.events.length}</span>
                </h2>
                <button
                  className="text-button"
                  onClick={() => setEventsExpanded(!eventsExpanded)}
                >
                  {eventsExpanded ? "收起记录" : "全部记录"}
                  <ChevronDown
                    size={12}
                    className={eventsExpanded ? "flipped" : ""}
                  />
                </button>
              </div>
              <div
                className={`event-list ${eventsExpanded ? "expanded" : ""}`}
                aria-live="polite"
                aria-relevant="additions"
              >
                {state.events.slice(0, eventsExpanded ? 80 : 4).map((event) => (
                  <div key={event.id} className={`event-row ${event.level}`}>
                    <time>
                      {new Date(event.time).toLocaleTimeString("zh-CN", {
                        hour12: false,
                      })}
                    </time>
                    <span className="event-level">
                      {event.level === "success"
                        ? "SUCCESS"
                        : event.level === "warning"
                          ? "WARN"
                          : "INFO"}
                    </span>
                    <span>{event.message}</span>
                  </div>
                ))}
              </div>
            </section>
          </section>

          <aside
            className={`config-sidebar panel ${rightOpen ? "is-open" : ""}`}
          >
            <div className="panel-header">
              <h2>
                <Settings2 size={16} />
                实验设置
              </h2>
              <div>
                <span className="local-tag">
                  <i />
                  仅本地
                </span>
                <IconButton
                  label="收起配置面板"
                  onClick={() => setRightOpen(false)}
                >
                  <PanelRight size={15} />
                </IconButton>
              </div>
            </div>
            <div className="panel-tabs" role="tablist" aria-label="设置类别">
              <button
                role="tab"
                aria-selected={panelTab === "config"}
                className={panelTab === "config" ? "active" : ""}
                onClick={() => setPanelTab("config")}
              >
                <Settings2 size={14} />
                实验配置
              </button>
              <button
                role="tab"
                aria-selected={panelTab === "presets"}
                className={panelTab === "presets" ? "active" : ""}
                onClick={() => setPanelTab("presets")}
              >
                <RotateCcw size={14} />
                初始位置
              </button>
            </div>

            {panelTab === "config" && realMode ? (
              <DeviceConfigPanel device={device} />
            ) : panelTab === "config" ? (
              <div className="configuration-body">
                <div className="config-section template-section">
                  <div className="section-label">
                    <span>实验模板</span>
                    <span className="subtle-label">TEMPLATE</span>
                  </div>
                  <label className="template-select">
                    <span className="template-icon">
                      <Network size={21} />
                    </span>
                    <div>
                      <select
                        aria-label="实验模板"
                        value={draft.template}
                        disabled={!idle}
                        onChange={(e) =>
                          selectTemplate(e.target.value as TemplateId)
                        }
                      >
                        {Object.entries(TEMPLATE_INFO).map(([id, info]) => (
                          <option key={id} value={id}>
                            {info.name}
                          </option>
                        ))}
                      </select>
                      <small>{TEMPLATE_INFO[draft.template].subtitle}</small>
                    </div>
                    <ChevronDown size={14} />
                  </label>
                  <label className="field name-field">
                    <span>方案名称</span>
                    <input
                      aria-label="方案名称"
                      maxLength={100}
                      value={draft.name}
                      onChange={(e) => update("name", e.target.value)}
                    />
                  </label>
                </div>
                <div className="config-subtabs">
                  <button
                    className={configTab === "parameters" ? "active" : ""}
                    onClick={() => setConfigTab("parameters")}
                  >
                    基础参数
                  </button>
                  <button
                    className={configTab === "topology" ? "active" : ""}
                    onClick={() => setConfigTab("topology")}
                  >
                    子空间与拓扑
                  </button>
                </div>
                {configTab === "parameters" ? (
                  <>
                    <div className="config-section">
                      <div className="section-label">
                        <span>
                          <Hexagon size={12} />
                          控制算法
                        </span>
                        <span className="subtle-label">ALGORITHM</span>
                      </div>
                      <label className="select-field">
                        <select
                          aria-label="控制算法"
                          value={draft.algorithm}
                          onChange={(e) =>
                            update(
                              "algorithm",
                              e.target.value as ExperimentDraft["algorithm"],
                            )
                          }
                        >
                          <option value="bearing">Bearing · 向量 PI</option>
                          <option value="bearing_projection">
                            Bearing · 投影矩阵
                          </option>
                          <option value="subspace">Subspace · 矩阵权</option>
                        </select>
                        <ChevronDown size={13} />
                      </label>
                      <p className="field-help">算法选项仅作为前端配置保存。</p>
                      <div className="field-grid">
                        <NumberField
                          label="控制频率"
                          value={draft.controlHz}
                          onChange={(v) => update("controlHz", v)}
                          min={1}
                          max={200}
                          step={1}
                          unit="Hz"
                        />
                        <NumberField
                          label="速度上限"
                          value={draft.speedLimit}
                          onChange={(v) => update("speedLimit", v)}
                          min={0.01}
                          max={0.3}
                          step={0.01}
                          unit="m/s"
                        />
                        <NumberField
                          label="构型尺度"
                          value={draft.spacing}
                          onChange={(v) => update("spacing", v)}
                          min={0.3}
                          max={1.5}
                          unit="m"
                        />
                        <NumberField
                          label="反馈增益"
                          value={draft.gain}
                          onChange={(v) => update("gain", v)}
                          min={0.01}
                          max={10}
                          unit="k"
                        />
                      </div>
                    </div>
                    <div className="config-section">
                      <div className="section-label">
                        <span>
                          <Box size={13} />
                          车辆映射
                        </span>
                        <span className="subtle-label">
                          {draft.vehicles.length} VEHICLES
                        </span>
                      </div>
                      <div className="vehicle-mapping">
                        {draft.vehicles.map((vehicle, i) => (
                          <div key={vehicle.id}>
                            <span className="mapping-id">
                              <i
                                style={{ background: state.bodies[i]?.color }}
                              />
                              {vehicle.id}
                            </span>
                            <input
                              aria-label={`${vehicle.id} 地址`}
                              value={vehicle.address}
                              onChange={(e) =>
                                update(
                                  "vehicles",
                                  draft.vehicles.map((v) =>
                                    v.id === vehicle.id
                                      ? { ...v, address: e.target.value }
                                      : v,
                                  ),
                                )
                              }
                            />
                            <select
                              aria-label={`${vehicle.id} 角色`}
                              value={vehicle.role}
                              onChange={(e) =>
                                update(
                                  "vehicles",
                                  draft.vehicles.map((v) =>
                                    v.id === vehicle.id
                                      ? {
                                          ...v,
                                          role: e.target.value as typeof v.role,
                                        }
                                      : v,
                                  ),
                                )
                              }
                            >
                              <option value="leader">Leader</option>
                              <option value="follower">Follower</option>
                              <option value="peer">Peer</option>
                            </select>
                          </div>
                        ))}
                      </div>
                      <p className="field-help">
                        地址为演示配置，不建立网络连接。
                      </p>
                    </div>
                    <div className="config-section">
                      <div className="switch-row">
                        <div>
                          <strong>拓扑阶段切换</strong>
                          <span>
                            {draft.algorithm === "subspace"
                              ? "按演示计时切换连接图"
                              : "选择 Subspace 后可配置"}
                          </span>
                        </div>
                        <Toggle
                          label="拓扑阶段切换"
                          checked={
                            draft.switching && draft.algorithm === "subspace"
                          }
                          disabled={draft.algorithm !== "subspace"}
                          onChange={(v) => update("switching", v)}
                        />
                      </div>
                      <button
                        className="text-button topology-link"
                        onClick={() => setConfigTab("topology")}
                      >
                        配置子空间与切换阶段
                        <ArrowRight size={13} />
                      </button>
                    </div>
                  </>
                ) : (
                  <>
                    <div className="config-section">
                      <div className="section-label">
                        <span>自由方向与仿射偏置</span>
                        <span className="subtle-label">XY</span>
                      </div>
                      <div className="field-grid">
                        <NumberField
                          label="自由方向 X"
                          value={draft.freeX}
                          onChange={(v) => update("freeX", v)}
                        />
                        <NumberField
                          label="自由方向 Y"
                          value={draft.freeY}
                          onChange={(v) => update("freeY", v)}
                        />
                        <NumberField
                          label="偏置 X"
                          value={draft.biasX}
                          onChange={(v) => update("biasX", v)}
                          unit="m"
                        />
                        <NumberField
                          label="偏置 Y"
                          value={draft.biasY}
                          onChange={(v) => update("biasY", v)}
                          unit="m"
                        />
                      </div>
                      <div className="formula-preview">
                        <span>自由方向</span>
                        <code>
                          span&#123;({draft.freeX}, {draft.freeY})&#125;
                        </code>
                        <small>配置预览 · 未计算约束矩阵</small>
                      </div>
                    </div>
                    <div className="config-section">
                      <div className="switch-row">
                        <div>
                          <strong>拓扑阶段切换</strong>
                          <span>仅用于子空间示例</span>
                        </div>
                        <Toggle
                          label="拓扑阶段切换"
                          checked={
                            draft.switching && draft.algorithm === "subspace"
                          }
                          disabled={draft.algorithm !== "subspace"}
                          onChange={(v) => update("switching", v)}
                        />
                      </div>
                      <div className="stage-list">
                        {draft.stages.map((s, i) => (
                          <div
                            className={`stage-row ${stage === i && state.config.switching ? "current" : ""}`}
                            key={i}
                          >
                            <span className="stage-node">{i + 1}</span>
                            <div>
                              <input
                                aria-label={`阶段 ${i + 1} 名称`}
                                maxLength={100}
                                value={s.name}
                                onChange={(e) =>
                                  update(
                                    "stages",
                                    draft.stages.map((stage, j) =>
                                      j === i
                                        ? { ...stage, name: e.target.value }
                                        : stage,
                                    ),
                                  )
                                }
                              />
                              <div className="stage-fields">
                                <label>
                                  <input
                                    aria-label={`阶段 ${i + 1} 开始时间`}
                                    type="number"
                                    min="0"
                                    max="3600"
                                    step="1"
                                    disabled={i === 0}
                                    value={s.startS}
                                    onChange={(e) =>
                                      update(
                                        "stages",
                                        draft.stages.map((stage, j) =>
                                          j === i
                                            ? {
                                                ...stage,
                                                startS: Number(e.target.value),
                                              }
                                            : stage,
                                        ),
                                      )
                                    }
                                  />
                                  <span>s</span>
                                </label>
                                <select
                                  aria-label={`阶段 ${i + 1} 连接图`}
                                  value={s.pattern}
                                  onChange={(e) =>
                                    update(
                                      "stages",
                                      draft.stages.map((stage, j) =>
                                        j === i
                                          ? {
                                              ...stage,
                                              pattern: e.target
                                                .value as Pattern,
                                            }
                                          : stage,
                                      ),
                                    )
                                  }
                                >
                                  {Object.entries(PATTERN_LABELS).map(
                                    ([id, label]) => (
                                      <option key={id} value={id}>
                                        {label}
                                      </option>
                                    ),
                                  )}
                                </select>
                              </div>
                            </div>
                            <IconButton
                              label={`删除阶段 ${i + 1}`}
                              disabled={i === 0}
                              onClick={() =>
                                update(
                                  "stages",
                                  draft.stages.filter((_, j) => j !== i),
                                )
                              }
                            >
                              <X size={12} />
                            </IconButton>
                          </div>
                        ))}
                      </div>
                      <button
                        className="button secondary small full-width"
                        disabled={draft.stages.length >= 8}
                        onClick={() =>
                          update("stages", [
                            ...draft.stages,
                            {
                              name: `阶段 ${draft.stages.length + 1}`,
                              startS:
                                draft.stages[draft.stages.length - 1].startS +
                                2,
                              pattern: "ring",
                            },
                          ])
                        }
                      >
                        <Plus size={12} />
                        添加阶段
                      </button>
                      <div className="switch-row repeat-row">
                        <span>循环切换</span>
                        <Toggle
                          label="循环切换"
                          checked={draft.repeatPeriod !== null}
                          onChange={(v) =>
                            update(
                              "repeatPeriod",
                              v
                                ? draft.stages[draft.stages.length - 1].startS +
                                    2
                                : null,
                            )
                          }
                        />
                      </div>
                      {draft.repeatPeriod !== null && (
                        <NumberField
                          label="循环周期"
                          value={draft.repeatPeriod}
                          onChange={(v) => update("repeatPeriod", v)}
                          unit="s"
                        />
                      )}
                    </div>
                  </>
                )}
                <div className="config-actions">
                  <span className={`draft-state ${dirty ? "dirty" : ""}`}>
                    <i />
                    {dirty ? "草稿有改动，应用后生效" : "当前配置已应用至演示"}
                  </span>
                  <button
                    className="button primary full-width"
                    disabled={!idle}
                    onClick={apply}
                  >
                    <Check size={14} />
                    应用演示配置
                  </button>
                  <div className="action-pair">
                    <button className="button secondary" onClick={() => save()}>
                      <Save size={13} />
                      保存草稿
                    </button>
                    <button
                      className="button secondary"
                      onClick={() => {
                        try {
                          const next = loadBundle(window.localStorage);
                          if (next.error) throw new Error(next.error);
                          setDraft(next.bundle.draft);
                          setPresets(next.bundle.presets);
                          setPresetId(next.bundle.selectedPresetId);
                          log("已重新加载浏览器保存的配置");
                        } catch (error) {
                          setNotice((error as Error).message);
                        }
                      }}
                    >
                      <RotateCcw size={13} />
                      重新加载
                    </button>
                  </div>
                  <div className="file-actions">
                    <button
                      className="text-button"
                      disabled={!idle}
                      onClick={() => fileInput.current?.click()}
                    >
                      <Upload size={12} />
                      导入 JSON
                    </button>
                    <button
                      className="text-button"
                      onClick={() => {
                        try {
                          const next = bundle();
                          parseBundle(JSON.stringify(next));
                          downloadBundle(next);
                          log("配置已导出为 JSON", "success");
                        } catch (error) {
                          setNotice((error as Error).message);
                        }
                      }}
                    >
                      <Download size={12} />
                      导出 JSON
                    </button>
                  </div>
                </div>
              </div>
            ) : (
              <div className="configuration-body presets-body">
                <div className="config-section">
                  <div className="section-label">
                    <span>初始位置方案</span>
                    <span className="subtle-label">WORLD / m</span>
                  </div>
                  <label className="select-field">
                    <select
                      aria-label="初始位置方案"
                      value={preset?.id ?? ""}
                      onChange={(e) => {
                        setPresetId(e.target.value);
                        setPresetPreview(true);
                      }}
                    >
                      <option value="" disabled>
                        请选择方案
                      </option>
                      {compatiblePresets.map((p) => (
                        <option value={p.id} key={p.id}>
                          {p.name}
                        </option>
                      ))}
                    </select>
                    <ChevronDown size={13} />
                  </label>
                  <button
                    className="button secondary full-width capture-button"
                    disabled={
                      !idle ||
                      presets.length >= 100 ||
                      (realMode &&
                        (!device.available ||
                          !state.bodies.every((body) => body.online)))
                    }
                    onClick={capture}
                  >
                    <Crosshair size={14} />
                    {realMode ? "采集当前动捕位置" : "采集当前模拟位置"}
                  </button>
                </div>
                {preset ? (
                  <>
                    <div className="config-section">
                      <label className="field">
                        <span>方案名称</span>
                        <input
                          aria-label="初始位置方案名称"
                          maxLength={100}
                          value={preset.name}
                          onChange={(e) => editPreset({ name: e.target.value })}
                        />
                      </label>
                      <div className="preset-table">
                        <div className="preset-table-head">
                          <span>刚体</span>
                          <span>X / m</span>
                          <span>Y / m</span>
                        </div>
                        {preset.positions.map((position, i) => (
                          <div
                            className="preset-position"
                            key={position.vehicleId}
                          >
                            <span>
                              <i
                                style={{ background: state.bodies[i]?.color }}
                              />
                              {position.vehicleId}
                            </span>
                            {(["x", "y"] as const).map((axis) => (
                              <input
                                aria-label={`${position.vehicleId} 初始 ${axis.toUpperCase()}`}
                                key={axis}
                                type="number"
                                min="-2"
                                max="2"
                                step="0.05"
                                value={position[axis]}
                                onChange={(e) =>
                                  editPreset({
                                    positions: preset.positions.map((p) =>
                                      p.vehicleId === position.vehicleId
                                        ? {
                                            ...p,
                                            [axis]: Number(e.target.value),
                                          }
                                        : p,
                                    ),
                                  })
                                }
                              />
                            ))}
                          </div>
                        ))}
                      </div>
                      <div className="preset-note">
                        <MapPin size={14} />
                        <span>
                          恢复 XY 位置；不要求最终朝向。
                          <br />
                          场地坐标范围：−
                          {realMode
                            ? (device.status?.arenaLimit ?? 2)
                            : 2} 至{" "}
                          {realMode ? (device.status?.arenaLimit ?? 2) : 2} m。
                        </span>
                      </div>
                      <div className="switch-row">
                        <span>在地图上预览目标位置</span>
                        <Toggle
                          label="预览初始位置"
                          checked={presetPreview}
                          onChange={setPresetPreview}
                        />
                      </div>
                    </div>
                    <div className="config-section">
                      <div className="reset-illustration">
                        <RotateCcw size={25} />
                        <div>
                          <strong>逐车复位</strong>
                          <span>
                            {state.bodies.map((b) => b.id).join(" → ")}
                          </span>
                        </div>
                      </div>
                      <p className="field-help">
                        {realMode
                          ? "逐车运行 XY 位置反馈闭环，不恢复最终朝向。沿用配置中的避障过滤，无路径规划；每车超时 60 秒后停车。"
                          : "按顺序播放返回动画。示意路径不包含避障或真实控制。"}
                      </p>
                      <button
                        className="button primary full-width"
                        disabled={!canMove}
                        onClick={reset}
                      >
                        <RotateCcw size={14} />
                        {realMode ? "执行实车复位" : "一键复位演示"}
                      </button>
                    </div>
                    <div className="config-actions">
                      <div className="action-pair">
                        <button
                          className="button secondary"
                          onClick={() => save()}
                        >
                          <Save size={13} />
                          保存方案
                        </button>
                        <button
                          className="button secondary delete-button"
                          disabled={!idle}
                          onClick={() => {
                            const next = presets.filter(
                              (p) => p.id !== preset.id,
                            );
                            const nextId =
                              next.find((p) =>
                                presetMatches(
                                  p,
                                  state.bodies.map((b) => b.id),
                                ),
                              )?.id ?? "";
                            setPresets(next);
                            setPresetId(nextId);
                            setPresetPreview(false);
                            save({
                              version: 1,
                              draft,
                              presets: next,
                              selectedPresetId: nextId,
                            });
                          }}
                        >
                          <Trash2 size={13} />
                          删除方案
                        </button>
                      </div>
                      <p className="field-help">
                        方案保存在当前浏览器。可在实验配置中导出全部方案。
                      </p>
                    </div>
                  </>
                ) : (
                  <div className="empty-state">
                    暂无匹配此车辆组的方案。
                    <br />
                    采集当前位置即可创建。
                  </div>
                )}
              </div>
            )}
            <div className="config-bottom">
              <FileJson size={14} />
              <span>
                {realMode ? "真实设备适配" : "独立前端原型"} <i />{" "}
                {realMode ? "ROS1 / UDP" : "无设备连接"}
              </span>
              <CheckCircle2 size={13} />
            </div>
          </aside>
        </main>
        <footer className="app-footer">
          <span>
            <i />
            {realMode ? "真实设备模式" : "模拟引擎就绪"}
            <span className="footer-divider">/</span>
            {realMode
              ? device.available
                ? "本机适配服务在线"
                : "本机适配服务离线"
              : "本地浏览器运行"}
          </span>
          <span>
            SWARM LAB<span className="footer-divider">/</span>FRONTEND PREVIEW
          </span>
        </footer>
      </div>
      <input
        ref={fileInput}
        type="file"
        accept="application/json,.json"
        aria-label="导入配置文件"
        className="visually-hidden"
        onChange={(e) => void importFile(e.target.files?.[0])}
      />
      {helpOpen && (
        <div className="modal-backdrop" onClick={() => setHelpOpen(false)}>
          <section
            className="help-dialog panel"
            role="dialog"
            aria-modal="true"
            aria-labelledby="help-title"
            onClick={(e) => e.stopPropagation()}
          >
            <div className="panel-header">
              <h2 id="help-title">工作台使用说明</h2>
              <IconButton label="关闭说明" onClick={() => setHelpOpen(false)}>
                <X size={16} />
              </IconButton>
            </div>
            <div>
              <p>
                演示模式使用浏览器模拟数据；真实设备模式通过本机服务连接
                ROS1/VRPN、原有算法、底盘控制器和 UDP 通信。
              </p>
              <ol>
                <li>选择模板，编辑参数，点击“应用演示配置”。</li>
                <li>点击“启动演示”观察轨迹与拓扑；停止后可继续配置。</li>
                <li>选择刚体，进入地图选点，再点击“执行演示”。</li>
                <li>在初始位置面板编辑方案，点击“一键复位演示”。</li>
                <li>保存至浏览器，或导出 JSON 备份。</li>
                <li>
                  实车模式先应用 Python
                  配置，连接动捕，再授权控制；每次停止后重新授权。
                </li>
              </ol>
              <p className="field-help">
                二维地图使用左键拖动平移；三维地图使用左键旋转、Shift＋左键平移。
                两种视图均支持中键或右键拖动平移、滚轮缩放。选点模式下单击地图设置目标，
                可使用中键或右键平移视角。
              </p>
              <p className="field-help">
                Esc：停止动画并退出选点。急停需要手动解除。原有 Python
                实验入口保持原样。
              </p>
            </div>
          </section>
        </div>
      )}
    </div>
  );
}

function CompassIcon() {
  return <Crosshair size={16} />;
}
