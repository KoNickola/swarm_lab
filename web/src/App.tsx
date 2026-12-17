import FormationPreview, { legacyBearingFormation } from "./FormationPreview";
import {
  useEffect,
  useMemo,
  useState,
  type CSSProperties,
} from "react";
import {
  ArrowRight,
  Box,
  ChartLine,
  ChevronDown,
  Circle,
  CircleHelp,
  Crosshair,
  GitBranch,
  Grid3X3,
  Hexagon,
  History,
  MapPin,
  PanelLeft,
  PanelRight,
  Play,
  RotateCcw,
  Save,
  Search,
  Settings2,
  ShieldAlert,
  Square,
  Target,
  Terminal,
  Trash2,
  X,
} from "lucide-react";
import RecordingReplay from "./RecordingReplay";
import MapCard from "./MapCard";
import NumericInput from "./NumericInput";
import SimulationLeaderControls from "./SimulationLeaderControls";
import PositionVehicleForm from "./PositionVehicleForm";
import IconButton from "./IconButton";
import DeviceConfigPanel from "./DeviceConfigPanel";
import MocapPanel from "./MocapPanel";
import { useDeviceSession } from "./deviceSession";
import { arenaHalfExtents, DEFAULT_ARENA_LIMITS, inArena } from "./coordinates";
import {
  loadPositionVehicles, loadPresets, positionVehicleAddress, presetMatches, savePositionVehicles,
  type PositionVehicleProfile,
  savePresets, validPositionAddress, validatePositionPreset,
} from "./storage";
import type { ExperimentMode, InitialPosePreset, Layers, MotionTarget, Point } from "./types";

const modeLabels = {
  idle: "待机就绪",
  running: "工作台运行中",
  moving: "点选移动中",
  resetting: "同步复位中",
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
const roleLabels = { leader: "领航", follower: "跟随", peer: "节点" };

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

export default function App() {
  const [presets, setPresets] = useState<InitialPosePreset[]>(() => {
    try {
      return loadPresets(window.localStorage);
    } catch {
      return [];
    }
  });
  const [presetId, setPresetId] = useState("");
  const [visibleMocapIds, setVisibleMocapIds] = useState<Set<string> | null>(null);
  const device = useDeviceSession();
  const status = device.status;
  const experimentMode = status?.experimentMode ?? "numerical";
  const realMode = experimentMode === "real";
  const numerical = experimentMode === "numerical";
  const worldFrame = status?.worldFrame ?? "world";
  const arenaLimits = arenaHalfExtents(status?.arenaLimits ?? status?.arenaLimit ?? DEFAULT_ARENA_LIMITS);
  const positionLimits = realMode ? arenaLimits : Infinity;
  const [analysisOpen, setAnalysisOpen] = useState(false);
  const [replayRun, setReplayRun] = useState<string | null>(null);
  const [recordingFileName, setRecordingFileName] = useState("");
  const [recordingDestination, setRecordingDestination] = useState("default");
  const [recordingDirectory, setRecordingDirectory] = useState("");
  const [recordingSampleHz, setRecordingSampleHz] = useState<number | null>(null);
  const activeRecording = device.status?.activeRecording;
  const recordingOptions = device.status?.recordingOptions;
  const recordingSource = realMode ? "动捕" : "仿真";
  const destinations = recordingOptions?.destinations ?? [{ id: "default", path: "默认路径" }];
  const destination = destinations.find((item) =>
    activeRecording ? item.path === activeRecording.path : item.id === recordingDestination);
  const customDestination = activeRecording
    ? recordingDestination === "custom" || !destination
    : recordingDestination === "custom";
  const destinationId = customDestination ? "custom" : (destination ?? destinations[0]).id;
  const sampleHz = activeRecording?.sampleHz ?? recordingSampleHz ?? recordingOptions?.defaultSampleHz ?? 20;
  const replayLocked = Boolean(status?.armed);
  const showAnalysis = analysisOpen && !replayLocked;
  const mocapBodies = device.available && device.status?.connected
    ? (device.status.mocap?.bodies ?? device.status.bodies)
    : [];
  const mapMocapBodies = mocapBodies.filter((body) =>
    body.online && (visibleMocapIds === null || visibleMocapIds.has(body.id)) &&
    body.frameId.replace(/^\/+/u, "") === (device.status?.worldFrame ?? "world"),
  );
  const mapMocapIds = new Set(mapMocapBodies.map((body) => body.id));
  const state = {
    config: status?.config,
    bodies: status?.bodies.map((body) => ({
      ...body,
      online: body.online && device.available,
    })) ?? [],
    mode: status?.mode ?? "idle",
    elapsed: status?.elapsed ?? 0,
    motion: status?.motion,
    events: device.events,
  };
  const [positionVehicles, setPositionVehicles] = useState(() => loadPositionVehicles(window.localStorage));
  const [selectedId, setSelectedId] = useState("");
  const [view, setView] = useState<"2d" | "3d">("2d");
  const [layers, setLayers] = useState<Layers>({
    axes: true,
    trails: false,
    topology: true,
    obstacles: true,
    labels: true,
  });
  const [showExperimentLayer, setShowExperimentLayer] = useState(false);
  const [panelTab, setPanelTab] = useState<"config" | "presets">("config");
  const [leftOpen, setLeftOpen] = useState(() => window.innerWidth > 1100);
  const [rightOpen, setRightOpen] = useState(() => window.innerWidth > 1100);
  const [query, setQuery] = useState("");
  const [collapsedBodyIds, setCollapsedBodyIds] = useState<Set<string>>(() => new Set());
  const [pickMode, setPickMode] = useState(false);
  const [target, setTarget] = useState<MotionTarget | null>(null);
  const [presetPreview, setPresetPreview] = useState(false);
  const [notice, setNotice] = useState("");
  const [helpOpen, setHelpOpen] = useState(false);
  const [eventsExpanded, setEventsExpanded] = useState(false);
  const idle = state.mode === "idle";
  // Keep stop and emergency controls visible when the settings drawer closes.
  const keepExecutionVisible = Boolean(status?.armed || !idle);
  const executionStatus = !device.available ? "等待实验服务"
    : modeLabels[state.mode];
  const showTopology = realMode ? showExperimentLayer : layers.topology;
  const listedBodies = realMode ? mocapBodies : state.bodies;
  const body = listedBodies.find((b) => b.id === selectedId) ?? listedBodies[0];
  const showLeaderControls = !realMode && state.config?.algorithm === "subspace";
  const leaderFollowing = showLeaderControls && Boolean(status?.simulationLeaderFollowing);
  const canEditLeaders = device.available && !status?.monitorOnly
    && (idle || (state.mode === "running" && device.ownsControl));
  const canDragLeader = leaderFollowing && canEditLeaders && !pickMode;
  const leaderCommand = (action: string, payload: Record<string, unknown>) =>
    device.command(action, { revision: status?.revision, ...payload });
  const hasObservedVelocity = (id: string) =>
    mocapBodies.find((item) => item.id === id)?.velocityAvailable !== false;
  const configuredIds = new Set(state.bodies.map((body) => body.id));
  const configuredAddresses = new Map(status?.config.vehicles.map((vehicle) => [vehicle.vehicle_id, vehicle.address]));
  const positionAddresses = new Map([...positionVehicles].flatMap(([id, profile]) =>
    profile.model === "m5stack" ? [[id, positionVehicleAddress(id, profile)] as const] : []));
  const positionAddressErrors = new Map<string, string>();
  for (const [id, address] of positionAddresses) {
    if (!validPositionAddress(address)) {
      positionAddressErrors.set(id, "请输入有效的单播 IPv4");
    } else if ([...configuredAddresses, ...positionAddresses].some(([other, value]) =>
      other !== id && value === address)) {
      positionAddressErrors.set(id, "该 IP 已分配给另一辆车");
    }
  }
  const positionIds = new Set([...configuredIds, ...positionVehicles.keys()]);
  const positionBodies = realMode
    ? [...state.bodies, ...mocapBodies.filter((item) => !configuredIds.has(item.id))]
    : state.bodies;
  const readyPositionBodies = positionBodies.filter((body) =>
    (!realMode || (positionIds.has(body.id) &&
      (!positionVehicles.has(body.id) || positionAddresses.has(body.id)) &&
      !positionAddressErrors.has(body.id))) &&
    body.velocityAvailable !== false &&
    body.online && body.frameId.replace(/^\/+/, "") === worldFrame &&
    inArena(body, positionLimits),
  );
  const readyPositionIds = new Set(readyPositionBodies.map((body) => body.id));
  const canTarget = (id: string) =>
    readyPositionIds.has(id) && (!realMode || !status?.armed || !positionVehicles.has(id));
  const move = (targets: MotionTarget[], reset = false) => {
    const bindings = Object.fromEntries(targets.flatMap(({ vehicleId }) => {
      const profile = positionVehicles.get(vehicleId);
      return realMode && profile?.model === "m5stack"
        ? [[vehicleId, { ...profile, settings: { address: positionVehicleAddress(vehicleId, profile) } }]]
        : [];
    }));
    return device.command(reset ? "reset" : "move", {
      targets: targets.map(({ vehicleId, x, y }) => ({ vehicleId, x, y })),
      frame: worldFrame,
      ...(Object.keys(bindings).length ? { positioningVehicles: bindings } : {}),
    });
  };
  const compatiblePresets = presets.filter((preset) =>
    preset.frame === worldFrame && (realMode
      ? preset.positions.some(({ vehicleId }) => positionIds.has(vehicleId))
      : presetMatches(preset, [...configuredIds])),
  );
  const preset =
    compatiblePresets.find((p) => p.id === presetId) ?? compatiblePresets[0];
  const edges = status?.edges ?? [];
  const stage = status?.stage ?? -1;
  const stageCount = state.config?.topology.stages?.length ?? 0;
  const positioning = ["moving", "resetting"].includes(state.mode);
  const formation = useMemo(() => {
    if (!status) return null;
    if (status.formationPreview !== undefined) return status.formationPreview;
    return legacyBearingFormation(status.config);
  }, [status]);
  const feedbackReady = device.available && state.bodies.length > 0 &&
    state.bodies.every((body) => body.online && body.frameId.replace(/^\/+/, "") === worldFrame);
  const startBlocked = !device.available ? "本机实验服务未连接"
    : status?.mode === "estop" ? "请先解除急停"
    : status?.monitorOnly ? "服务处于只读监测模式"
    : status?.mode === "fault" ? "请先停止并确认故障已处理"
    : !idle ? ""
    : !status?.connected ? "请先连接动捕"
    : device.busy ? "正在处理设备请求"
    : status.controlFeedbackProblem ??
      (status.bodies.every((body) => body.online) ? "" : "实验车辆缺少有效的实时 pose/twist");
  const canExecute = idle && device.available && !device.busy && !status?.monitorOnly && !status?.armed;
  const canStart = canExecute && (realMode ? !startBlocked : feedbackReady);
  const canPosition = canExecute && (!realMode || Boolean(status?.connected));
  const resetTargets = preset?.positions.filter(({ vehicleId }) =>
    realMode ? canTarget(vehicleId) : configuredIds.has(vehicleId),
  ) ?? [];
  const skippedResetIds = preset?.positions.filter(({ vehicleId }) => !canTarget(vehicleId))
    .map(({ vehicleId }) => vehicleId) ?? [];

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
    const command = device.command;
    const key = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        setHelpOpen(false);
        if (showAnalysis) return;
        if (device.available || status?.armed) void command("stop");
        setPickMode(false);
        setTarget(null);
      }
    };
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [device.available, device.command, showAnalysis, status?.armed]);
  useEffect(() => {
    if (state.mode !== "idle") setPickMode(false);
  }, [state.mode]);

  useEffect(() => {
    setPickMode(false);
    setTarget(null);
    setPresetPreview(false);
    setVisibleMocapIds(null);
  }, [experimentMode, status?.revision]);

  const save = (next = presets) => {
    try {
      if (preset && next.includes(preset)) validatePositionPreset(preset, positionLimits);
      savePresets(window.localStorage, next);
      setNotice("");
      device.log("初始位置方案已保存到浏览器", "success");
    } catch (error) {
      setNotice((error as Error).message);
    }
  };
  const selectBody = (id: string) => {
    setSelectedId(id);
    setTarget(null);
  };
  const chooseTarget = (x: number, y: number) => {
    if (!idle || !body) return;
    if (!canTarget(body.id)) {
      setNotice("请选择反馈已就绪的实验车辆");
      return;
    }
    setTarget({ vehicleId: body.id, x, y });
    device.log(`${body.id} 目标已选定：(${fixed(x, 2)}, ${fixed(y, 2)}) m`);
  };
  const capture = () => {
    if (realMode ? readyPositionBodies.length === 0 : !feedbackReady) {
      setNotice("采集需要至少一辆已登记底盘地址且反馈就绪的车辆");
      return;
    }
    const next: InitialPosePreset = {
      id: `preset-${Date.now()}`,
      name: `自定义初始位置 ${compatiblePresets.length + 1}`,
      frame: worldFrame,
      positions: (realMode ? readyPositionBodies : state.bodies).map((b) => ({
        vehicleId: b.id,
        x: Number(fixed(b.x)),
        y: Number(fixed(b.y)),
        yaw: b.yaw,
      })),
    };
    setPresets((old) => [...old, next]);
    setPresetId(next.id);
    setPresetPreview(true);
    device.log("已采集当前位置，保存方案后可在两个实验模式中使用");
  };
  const updatePositionVehicle = (id: string, profile: PositionVehicleProfile | null) => {
    const next = new Map(positionVehicles);
    if (profile) next.set(id, profile);
    else next.delete(id);
    setPositionVehicles(next);
    try {
      savePositionVehicles(window.localStorage, next);
    } catch (error) {
      setNotice((error as Error).message);
    }
  };
  const editPreset = (change: Partial<InitialPosePreset>) => {
    if (preset)
      setPresets((old) =>
        old.map((p) => (p.id === preset.id ? { ...p, ...change } : p)),
      );
  };
  const reset = () => {
    if (!preset || !canPosition || resetTargets.length === 0) return;
    try {
      validatePositionPreset({ ...preset, positions: resetTargets }, positionLimits);
      void move(resetTargets, true);
      setTarget(null);
      setPresetPreview(true);
    } catch (error) {
      setNotice((error as Error).message);
    }
  };
  const switchExperiment = async (mode: ExperimentMode) => {
    if (mode === experimentMode) return;
    if (await device.command("switch-experiment", { mode })) setNotice("");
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
            aria-current={showAnalysis ? undefined : "page"}
            className={showAnalysis ? undefined : "rail-active"}
            onClick={() => {
              setAnalysisOpen(false);
              setPanelTab("config");
              setRightOpen(true);
            }}
          >
            <Grid3X3 />
            <span>实验工作台</span>
          </IconButton>
          <IconButton
            label={replayLocked ? "数据分析（停止实验后可进入）" : "数据分析"}
            disabled={replayLocked}
            aria-current={showAnalysis ? "page" : undefined}
            className={showAnalysis ? "rail-active" : undefined}
            onClick={() => setAnalysisOpen(true)}
          >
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
              SWARM LAB
            </span>
            <small>EXPERIMENT WORKSPACE</small>
          </a>
          <h1>{showAnalysis ? "数据分析" : "实验工作台"}</h1>
          {!showAnalysis && <div className="topbar-right">
            {(!realMode || keepExecutionVisible) && (
              <span className={`runtime-status ${state.mode === "estop" ? "danger" : ""}`} role="status">
                <i />
                {executionStatus}
              </span>
            )}
            {state.mode === "running" && (
              <span className="experiment-elapsed" aria-label="本次运行计时">{elapsedLabel(state.elapsed)}</span>
            )}
          </div>}
        </header>

        {showAnalysis ? <RecordingReplay runId={replayRun} onOpen={setReplayRun} arenaLimits={arenaLimits} /> : <>
        <div className="source-toolbar panel">
          <div className="segmented" role="group" aria-label="实验模式">
            <button
              aria-pressed={numerical}
              className={numerical ? "active" : ""}
              disabled={device.busy || !device.available}
              onClick={() => void switchExperiment("numerical")}
            >
              纯数值仿真
            </button>
            <button
              aria-pressed={experimentMode === "simulation"}
              className={experimentMode === "simulation" ? "active" : ""}
              disabled={device.busy || !device.available}
              onClick={() => void switchExperiment("simulation")}
            >
              平台仿真
            </button>
            <button
              aria-pressed={realMode}
              className={realMode ? "active" : ""}
              disabled={device.busy || !device.available}
              onClick={() => void switchExperiment("real")}
            >
              真实实验
            </button>
          </div>
          {realMode && <MocapPanel device={device} />}
        </div>
        {(device.error || status?.fault) && (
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
            软件急停已锁定，已释放控制权。解除后需手动启动新任务。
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
                <span className="count-badge">{listedBodies.length}</span>
              </h2>
              <IconButton
                label="收起刚体列表"
                onClick={() => setLeftOpen(false)}
              >
                <PanelLeft size={15} />
              </IconButton>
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
            {realMode && device.status?.connected && (
              <div className="mocap-list-actions" aria-label="空间视图显示筛选">
                <button className="button secondary"
                  onClick={() => {
                    const selected = new Set<string>();
                    for (const vehicle of device.status?.config.vehicles ?? []) {
                      const id = vehicle.vehicle_id;
                      const matches = mocapBodies.filter((item) => item.id.split("/").pop() === id);
                      selected.add(matches.some((item) => item.id === id) || matches.length !== 1
                        ? id : matches[0].id);
                    }
                    setVisibleMocapIds(selected);
                  }}>
                  套用实验车辆
                </button>
                <button className="button secondary" onClick={() => setVisibleMocapIds(null)}>显示全部</button>
              </div>
            )}
            <div className="body-list">
              {listedBodies
                .filter((b) => b.id.toLowerCase().includes(query.toLowerCase()))
                .map((b) => {
                  const expanded = !collapsedBodyIds.has(b.id);
                  const detailsId = `body-details-${encodeURIComponent(b.id)}`;
                  return (
                    <div
                      className={`body-entry ${body?.id === b.id ? "is-selected" : ""}`}
                      style={{ "--body-color": b.color } as CSSProperties}
                      key={b.id}
                    >
                      <div className="body-entry-heading">
                        {realMode && (
                          <input type="checkbox" aria-label={`显示刚体 ${b.id}`}
                            checked={visibleMocapIds === null || visibleMocapIds.has(b.id)}
                            onChange={(event) => {
                              const checked = event.target.checked;
                              setVisibleMocapIds((previous) => {
                                const next = new Set(previous ?? mocapBodies.map((item) => item.id));
                                if (checked) next.add(b.id);
                                else next.delete(b.id);
                                return next;
                              });
                            }} />
                        )}
                        <button className="body-card"
                          onClick={() => selectBody(b.id)}
                          aria-pressed={body?.id === b.id}
                        >
                          <span className="body-card-top">
                            <span className="body-identity-mark" aria-hidden="true" />
                            <strong title={b.id}>{b.id.split("/").pop()}</strong>
                          </span>
                          <span className="body-card-meta">
                            <span className="role-tag">{realMode && !state.bodies.some((participant) => participant.id === b.id)
                              ? "观测" : roleLabels[b.role]}</span>
                            {realMode && (
                              <span className={`body-row-status ${b.online ? "" : "offline"}`}>
                                <i className="online-dot" aria-hidden="true" />
                                {b.online ? "在线" : "离线"}
                              </span>
                            )}
                          </span>
                        </button>
                        <IconButton
                          label={`${expanded ? "折叠" : "展开"}刚体 ${b.id} 详情`}
                          aria-expanded={expanded}
                          aria-controls={detailsId}
                          onClick={() => setCollapsedBodyIds((previous) => {
                            const next = new Set(previous);
                            if (next.has(b.id)) next.delete(b.id);
                            else next.add(b.id);
                            return next;
                          })}
                        >
                          <ChevronDown size={14} className={expanded ? "flipped" : undefined} />
                        </IconButton>
                      </div>
                      <div id={detailsId} hidden={!expanded}>
                        <dl className="body-metrics" aria-label={`${b.id} 详细数据`}>
                          {(["x", "y", "z"] as const).map((axis) => (
                            <div key={axis}>
                              <dt>{axis.toUpperCase()} <small>m</small></dt>
                              <dd>{!b.online ? "—" : fixed(b[axis])}</dd>
                            </div>
                          ))}
                          <div>
                            <dt>航向</dt>
                            <dd>{!b.online ? "—" : fixed((b.yaw * 180) / Math.PI, 1)}<small> °</small></dd>
                          </div>
                          <div className="body-speed-metric">
                            <dt>平面速度</dt>
                            <dd>{!b.online || (realMode && !hasObservedVelocity(b.id))
                              ? "—" : fixed(Math.hypot(b.vx, b.vy))}<small> m/s</small></dd>
                          </div>
                        </dl>
                        {realMode && (
                          <PositionVehicleForm id={b.id} profile={positionVehicles.get(b.id)}
                            disabled={!idle || Boolean(status?.armed)}
                            addressError={positionAddressErrors.get(b.id)}
                            onChange={(profile) => updatePositionVehicle(b.id, profile)} />
                        )}
                      </div>
                    </div>
                  );
                })}
              {!listedBodies.some((b) =>
                b.id.toLowerCase().includes(query.toLowerCase()),
              ) && <div className="empty-state">{realMode && !device.status?.connected
                ? "连接动捕后自动发现刚体"
                : !device.available ? "等待实验服务"
                : realMode && !listedBodies.length ? "等待发布刚体位姿" : "没有匹配的刚体"}</div>}
            </div>
          </aside>

          <section className="center-column">
            <MapCard
              map={{
                bodies: realMode ? mapMocapBodies : state.bodies,
                pointMasses: numerical,
                selectedId: body?.id ?? "",
                view,
                layers: { ...layers, topology: showTopology, trails: layers.trails && !positioning },
                edges: edges.filter(([a, b]) => !realMode || (mapMocapIds.has(a) && mapMocapIds.has(b))),
                arenaLimits: realMode ? arenaLimits : undefined,
                showArena: realMode,
                positionLimits,
                staticObstacles: (state.config?.static_obstacles as
                  { x: number; y: number; radius_m: number }[] | undefined) ?? [],
                target,
                preset: presetPreview ? preset : undefined,
                pickMode: pickMode && idle,
                onSelect: selectBody,
                onTarget: chooseTarget,
                dragContext: `${experimentMode}:${status?.revision}:${state.mode}`,
                onDragBody: canDragLeader ? (vehicleId: string, point: Point) => leaderCommand(
                  "simulation-leader-drag", { vehicleId, ...point, running: state.mode === "running" },
                ) : undefined,
              }}
              sceneLabel={realMode ? "动捕场景" : "仿真场景"}
              frameLabel={worldFrame}
              topologyLabel="实验拓扑与期望构型"
              onViewChange={setView}
              onLayerChange={(key, checked) => {
                if (realMode && key === "topology") setShowExperimentLayer(checked);
                else setLayers((old) => ({ ...old, [key]: checked }));
              }}
              toolbarStart={!leftOpen && (
                <IconButton label="展开刚体列表" onClick={() => setLeftOpen(true)}>
                  <PanelLeft size={15} />
                </IconButton>
              )}
              toolbarEnd={!rightOpen && (
                <IconButton label="展开配置面板" onClick={() => setRightOpen(true)}>
                  <PanelRight size={15} />
                </IconButton>
              )}
              stageContent={<>
                {pickMode && body && (
                  <div className="map-pick-hint">
                    <Crosshair size={14} />
                    点击地图，为 {body.id} 选择目标点
                  </div>
                )}
                {presetPreview && (
                  <div className="preset-preview-badge">
                    <MapPin size={12} />
                    初始位置预览
                  </div>
                )}
              </>}
              controls={device.available && device.status?.connected && (
                <div className="mocap-recording-toolbar" role="group" aria-label={`${recordingSource}录制`}>
                  <fieldset className="recording-fields" disabled={device.busy || Boolean(device.status.recordingId)}>
                    <label>录制文件名
                      <input type="text" maxLength={64} placeholder="poses.csv"
                        value={activeRecording?.fileName ?? recordingFileName}
                        onChange={(event) => setRecordingFileName(event.target.value)} />
                    </label>
                    <label>保存路径
                      <select value={destinationId} title={activeRecording?.path ?? destination?.path}
                        onChange={(event) => setRecordingDestination(event.target.value)}>
                        {destinations.map((item) => <option key={item.id} value={item.id}>{item.path}</option>)}
                        <option value="custom">自定义目录…</option>
                      </select>
                    </label>
                    <label>录制帧率
                      <select value={sampleHz} onChange={(event) => setRecordingSampleHz(Number(event.target.value))}>
                        {(recordingOptions?.sampleRates ?? [20]).map((rate) =>
                          <option key={rate} value={rate}>{rate} Hz</option>)}
                      </select>
                    </label>
                    {customDestination && <label className="recording-custom-directory">自定义保存目录
                      <input type="text" value={activeRecording?.path ?? recordingDirectory}
                        title={activeRecording?.path ?? recordingDirectory}
                        placeholder="输入本机绝对路径，支持 ~/"
                        autoComplete="off" spellCheck={false}
                        onChange={(event) => setRecordingDirectory(event.target.value)} />
                    </label>}
                  </fieldset>
                  <div className="recording-actions">
                    <button type="button" className={`button ${device.status.recordingId ? "secondary" : "primary"}`}
                      disabled={device.busy || device.status.recordingStopping
                        || (!device.status.recordingId && customDestination && !recordingDirectory.trim())}
                      onClick={() => {
                        if (device.status?.recordingId) void device.command("stop_recording");
                        else void device.command("start_recording", {
                          fileName: recordingFileName, sampleHz, destination: destinationId,
                          ...(customDestination ? { destinationPath: recordingDirectory.trim() } : {}),
                        });
                      }}>
                      {device.status.recordingId ? <Square size={14} aria-hidden="true" /> : <Circle size={14} aria-hidden="true" />}
                      {device.status.recordingStopping ? "正在保存…" : device.status.recordingId ? "停止录制" : `开始${recordingSource}录制`}
                    </button>
                    {device.status.recordingId ? (
                      <span className="recording-live" role="status">
                        {device.status.recordingStopping ? "正在保存录制" : `正在录制${recordingSource}位姿`}
                      </span>
                    ) : device.status.lastRecordingId && (
                      <button type="button" className="button secondary" disabled={replayLocked}
                        onClick={() => { setReplayRun(device.status?.lastRecordingId ?? null); setAnalysisOpen(true); }}>
                        <History size={14} aria-hidden="true" />
                        查看最近录制
                      </button>
                    )}
                  </div>
                  {device.status.recordingError && (
                    <p className="recording-error" role="alert">
                      <ShieldAlert size={15} aria-hidden="true" />
                      {recordingSource}录制失败：{device.status.recordingError}
                    </p>
                  )}
                </div>
              )}
            >
              {showLeaderControls && <SimulationLeaderControls
                key={`${status?.revision}:${body?.id}`}
                enabled={leaderFollowing} idle={idle} locked={!canEditLeaders}
                vehicleId={body?.id ?? ""}
                input={body ? status?.simulationLeaders?.[body.id] : undefined}
                onEnable={(enabled) => {
                  if (enabled) setPickMode(false);
                  void leaderCommand("simulation-leader-following", { enabled });
                }}
                onVelocity={(velocity) => void leaderCommand("simulation-leader-velocity", { vehicleId: body?.id, velocity })}
                onClear={() => void leaderCommand("simulation-leader-clear", { vehicleId: body?.id })}
              />}
              {(!realMode || status?.connected || panelTab === "presets" || keepExecutionVisible || pickMode || target) && (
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
                          ? "位置反馈闭环 · 沿用现有避障配置，无路径规划"
                          : "选中刚体，在地图上设置目标位置"}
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
                      disabled={!idle || !body || !canTarget(body.id)}
                      onClick={() => setPickMode(!pickMode)}
                    >
                      <Crosshair size={13} />
                      {pickMode ? "退出选点" : "选择目标"}
                    </button>
                    {target && (
                      <button
                        className="button primary small"
                        disabled={!canPosition || !canTarget(target.vehicleId)}
                        onClick={() => void move([target])}
                      >
                        <Play size={12} />
                        {realMode ? "执行实车移动" : "执行仿真移动"}
                      </button>
                    )}
                  </div>
                </div>
              )}
              {state.motion && (
                <div className="motion-progress" role="status">
                  <span>
                    {state.mode === "resetting"
                      ? "同步复位"
                      : `点选移动 · ${state.motion.targets[state.motion.index]?.vehicleId ?? ""}`}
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
            </MapCard>

            {showTopology && (
              <section className="panel experiment-topology">
                <div className="compact-heading">
                  <h2>
                    <GitBranch size={14} />
                    实验拓扑
                  </h2>
                  <span className="tiny-tag">{edges.length} 条边</span>
                </div>
                <div className="topology-overview">
                  <FormationPreview bodies={state.bodies} edges={edges} formation={formation} />
                  <div>
                    <strong>
                      {positioning
                        ? "位置闭环任务"
                        : stageCount > 0
                          ? stage >= 0 ? `阶段 ${stage + 1}` : "阶段待启动"
                          : "配置拓扑"}
                    </strong>
                    <span>
                      {positioning
                        ? "编队拓扑暂停"
                        : stageCount > 0
                          ? stage < 0
                            ? "等待首个有效控制周期"
                            : `阶段 ${stage + 1} / ${stageCount}`
                          : `${state.bodies.length} 个节点 · ${edges.length} 条边`}
                    </span>
                    {formation ? <span>期望构型 · XY 示意</span>
                      : state.config && <span>该配置仅显示连接关系</span>}
                    <small>
                      {state.config?.algorithm.toUpperCase().replaceAll("_", " ")}
                    </small>
                  </div>
                </div>
              </section>
            )}

            <section className="panel event-panel">
              <div className="compact-heading">
                <h2>
                  <Terminal size={14} />
                  操作记录{" "}
                  <span className="event-count">{state.events.length}</span>
                </h2>
                <button
                  className="text-button"
                  aria-expanded={eventsExpanded}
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
                {state.events.slice(0, eventsExpanded ? 80 : 1).map((event) => (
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
            className={`config-sidebar panel ${rightOpen ? "is-open" : ""} ${!rightOpen && keepExecutionVisible ? "execution-docked" : ""}`}
            aria-label="实验设置"
          >
            <div className="panel-header">
              <h2>
                <Settings2 size={16} />
                实验设置
              </h2>
              <div>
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

            <section className="experiment-control" aria-label="实验执行">
              {!rightOpen && <h2>实验执行</h2>}
              <div className="experiment-control-buttons">
                <button
                  className="button primary experiment-start"
                  data-testid="start-experiment"
                  disabled={!canStart}
                  aria-describedby={realMode && startBlocked ? "start-blocked-reason" : undefined}
                  onClick={() => {
                    void device.command("start");
                    setTarget(null);
                  }}
                >
                  <Play size={14} fill="currentColor" />
                  {realMode ? "启动真实实验" : numerical ? "启动纯数值仿真" : "启动平台仿真"}
                </button>
                <button
                  className="button secondary stop-button"
                  onClick={() => {
                    void device.command("stop");
                    setTarget(null);
                    setPickMode(false);
                  }}
                  disabled={(!device.available && !status?.armed) || (!realMode && idle)}
                >
                  <Square size={13} />
                  停止
                </button>
                <button
                  className={`button emergency ${state.mode === "estop" ? "latched" : ""}`}
                  disabled={!device.available && !status?.armed}
                  onClick={() => {
                    void device.command(state.mode === "estop" ? "clear-estop" : "estop");
                    setTarget(null);
                  }}
                >
                  <ShieldAlert size={16} />
                  {state.mode === "estop" ? "解除急停" : "急停"}
                </button>
              </div>
              {realMode && startBlocked && (
                <p id="start-blocked-reason" className="field-help" role="status">{startBlocked}</p>
              )}
            </section>

            {panelTab === "config" ? <DeviceConfigPanel device={device} /> : (
              <div className="configuration-body presets-body">
                <div className="config-section">
                  <div className="section-label">
                    <span>初始位置方案</span>
                    <span className="subtle-label">{worldFrame} / m</span>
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
                      (realMode ? readyPositionBodies.length === 0 : !feedbackReady)
                    }
                    onClick={capture}
                  >
                    <Crosshair size={14} />
                    {realMode ? "采集当前动捕位置" : "采集当前仿真位置"}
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
                        {preset.positions.map((position) => (
                          <div
                            className="preset-position"
                            key={position.vehicleId}
                          >
                            <span>
                              <i
                                style={{ background: state.bodies.find((body) => body.id === position.vehicleId)?.color }}
                              />
                              {position.vehicleId}
                            </span>
                            {(["x", "y"] as const).map((axis) => (
                              <NumericInput
                                aria-label={`${position.vehicleId} 初始 ${axis.toUpperCase()}`}
                                key={axis}
                                min={realMode ? -arenaLimits[axis] : undefined}
                                max={realMode ? arenaLimits[axis] : undefined}
                                step="0.05"
                                value={position[axis]}
                                onValueChange={(value) =>
                                  editPreset({
                                    positions: preset.positions.map((p) =>
                                      p.vehicleId === position.vehicleId
                                        ? {
                                            ...p,
                                            [axis]: value ?? position[axis],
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
                          {realMode && <><br />场地坐标范围为 X ±{arenaLimits.x} m、Y ±{arenaLimits.y} m。</>}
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
                          <strong>同步复位</strong>
                          <span>
                            {resetTargets.map(({ vehicleId }) => vehicleId).join("、") || "暂无可复位车辆"}
                          </span>
                        </div>
                      </div>
                      <p className="field-help">
                        所有目标车辆同时运行 XY 位置闭环并启用车间避障，整组超时 60 秒后停车。
                      </p>
                      {realMode && skippedResetIds.length > 0 && (
                        <p className="field-help">本次跳过不可控车辆：{skippedResetIds.join("、")}</p>
                      )}
                      <button
                        className="button primary full-width"
                        disabled={!canPosition || resetTargets.length === 0 ||
                          (!realMode && skippedResetIds.length > 0)}
                        onClick={reset}
                      >
                        <RotateCcw size={14} />
                        {realMode ? "执行实车复位" : "执行仿真复位"}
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
                            const nextId = compatiblePresets.find((item) => item.id !== preset.id)?.id ?? "";
                            setPresets(next);
                            setPresetId(nextId);
                            setPresetPreview(false);
                            save(next);
                          }}
                        >
                          <Trash2 size={13} />
                          删除方案
                        </button>
                      </div>
                      <p className="field-help">
                        方案保存在当前浏览器，可在两个实验模式中调用。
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
          </aside>
        </main>
        </>}
      </div>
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
                纯数值仿真按避障处理后的平面速度更新位置，默认无统一速度上限。平台仿真通过地面车底盘模型回传位姿和速度。
                真实实验通过 ROS 动捕获取反馈，通过 UDP 下发轮指令。
              </p>
              <ol>
                <li>选择 Python 实验配置，编辑参数后点击“校验并应用实验配置”。</li>
                <li>启动所选仿真，观察轨迹、拓扑和期望构型。</li>
                <li>选择实验车辆后可在地图上设置移动目标，或在初始位置面板执行同步复位。</li>
                <li>切换到真实实验后连接动捕。开始编队时点击“启动真实实验”。点选移动和初始位置复位仅检查目标车辆。</li>
              </ol>
              <p className="field-help">
                二维地图使用左键拖动平移；三维地图使用左键旋转、Shift＋左键平移。
                两种视图均支持中键或右键拖动平移、滚轮缩放。选点模式下单击地图设置目标，
                可使用中键或右键平移视角。
              </p>
              <p className="field-help">
                按 Esc 停止当前任务并退出选点。急停需要手动解除。
              </p>
            </div>
          </section>
        </div>
      )}
    </div>
  );
}
