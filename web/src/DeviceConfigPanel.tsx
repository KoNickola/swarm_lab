import { useEffect, useRef, useState } from "react";
import { Download, Save, Upload, PlugZap, Unplug } from "lucide-react";
import type { DeviceSession, RealConfig } from "./deviceSession";
import RealParameterGroups from "./RealParameterGroups";
import { taskMotionErrors } from "./taskMotion";
import { changeBearingRole, hasBearingRoles } from "./configRoles";
import {
  applyVehicleIpModes,
  automaticVehicleAddress,
  inferVehicleIpModes,
  remapVehicleIds,
  type VehicleIpMode,
} from "./configVehicles";

const STORAGE = "swarm-lab-real-draft:v1";

function parseEditor(text: string): RealConfig | null {
  try {
    const value = JSON.parse(text);
    if (
      !value ||
      typeof value !== "object" ||
      !value.runtime ||
      typeof value.runtime !== "object" ||
      typeof value.runtime.control_hz !== "number" ||
      typeof value.runtime.command_speed_limit_mps !== "number" ||
      typeof value.runtime.mocap_prefix !== "string" ||
      typeof value.runtime.udp_port !== "number" ||
      !value.formation_control ||
      typeof value.formation_control !== "object" ||
      !value.subspace_control ||
      typeof value.subspace_control !== "object" ||
      !value.ground_vehicle_control ||
      typeof value.ground_vehicle_control.controller_type !== "string" ||
      typeof value.name !== "string" ||
      typeof value.algorithm !== "string" ||
      typeof value.control_space !== "string" ||
      !Array.isArray(value.vehicles) ||
      value.vehicles.some(
        (v: { vehicle_id?: unknown; address?: unknown; role?: unknown }) =>
          !v ||
          typeof v.vehicle_id !== "string" ||
          typeof v.address !== "string" ||
          typeof v.role !== "string",
      ) ||
      !value.topology ||
      typeof value.topology !== "object" ||
      !value.leader_target_velocities ||
      typeof value.leader_target_velocities !== "object" ||
      Array.isArray(value.leader_target_velocities)
    )
      return null;
    if (
      value.topology.stages &&
      (!Array.isArray(value.topology.stages) ||
        value.topology.stages.some(
          (stage: { start_s?: unknown; active_edges?: unknown }) =>
            !stage ||
            typeof stage.start_s !== "number" ||
            !Array.isArray(stage.active_edges),
        ))
    )
      return null;
    return value as RealConfig;
  } catch {
    return null;
  }
}

export default function DeviceConfigPanel({
  device,
}: {
  device: DeviceSession;
}) {
  const [module, setModule] = useState("");
  const [text, setText] = useState("");
  const [message, setMessage] = useState("");
  const [loading, setLoading] = useState(false);
  const [vehicleIds, setVehicleIds] = useState<string[]>([]);
  const [mappingError, setMappingError] = useState("");
  const [ipModes, setIpModes] = useState<VehicleIpMode[]>([]);
  const file = useRef<HTMLInputElement>(null);
  const status = device.status;
  useEffect(() => {
    if (status) {
      setModule(status.configModule);
      setText(JSON.stringify(status.config, null, 2));
      setVehicleIds(status.config.vehicles.map((vehicle) => vehicle.vehicle_id));
      setIpModes((previous) =>
        previous.length === status.config.vehicles.length &&
        status.config.vehicles.every((vehicle, index) => {
          const current = parseEditor(text)?.vehicles[index];
          return current && vehicle.vehicle_id === current.vehicle_id &&
            vehicle.address === current.address && vehicle.role === current.role &&
            vehicle.platform === current.platform;
        })
          ? previous
          : inferVehicleIpModes(status.config),
      );
    }
  }, [status?.revision]);
  const config = parseEditor(text);
  const bearingRoles = Boolean(config && hasBearingRoles(config));
  const taskErrors = config ? taskMotionErrors(config) : [];
  const sourceIds = JSON.stringify(
    config?.vehicles.map((vehicle) => vehicle.vehicle_id) ?? [],
  );
  // Unrelated parameter edits retain pending vehicle identifiers.
  useEffect(() => {
    setVehicleIds(JSON.parse(sourceIds));
    setMappingError("");
  }, [sourceIds]);
  const mappingDirty = Boolean(
    config && vehicleIds.length === config.vehicles.length &&
    vehicleIds.some((id, index) => id.trim() !== config.vehicles[index].vehicle_id),
  );
  const autoIpError = config?.vehicles.findIndex((vehicle, index) =>
    ipModes[index] === "auto" && !automaticVehicleAddress(vehicle.vehicle_id),
  ) ?? -1;
  const vehicleError = mappingError || (autoIpError >= 0
    ? `槽位 ${autoIpError + 1} 的自动 IP 需要 car1–car174 编号；请完善编号或勾选自定义 IP。`
    : "");
  const invalidVehicles = mappingDirty || Boolean(vehicleError);
  const dirty = Boolean(
    status &&
    (invalidVehicles || module !== status.configModule ||
      text !== JSON.stringify(status.config, null, 2)),
  );
  const locked = Boolean(status?.connected || device.busy || loading);
  const editPath = (path: (string | number)[], value: unknown) => {
    if (!config) return;
    const next = structuredClone(config);
    let parent: Record<string | number, unknown> = next;
    for (const key of path.slice(0, -1)) {
      const child = parent[key];
      if (!child || typeof child !== "object") return;
      parent = child as Record<string | number, unknown>;
    }
    parent[path[path.length - 1]] = value;
    // Address edits in the communication group opt the corresponding slot into custom mode.
    if (path[0] === "vehicles" && typeof path[1] === "number" && path[2] === "address")
      setIpModes((previous) => previous.map((mode, index) => index === path[1] ? "custom" : mode));
    setText(JSON.stringify(next, null, 2));
  };
  const edit = (section: string, key: string, value: unknown) =>
    editPath([section, key], value);
  const report = (error: unknown) => setMessage((error as Error).message);
  const select = async (value: string) => {
    setLoading(true);
    try {
      const loaded = await device.loadConfig(value);
      setModule(value);
      setText(JSON.stringify(loaded.config, null, 2));
      setVehicleIds(loaded.config.vehicles.map((vehicle) => vehicle.vehicle_id));
      setIpModes(inferVehicleIpModes(loaded.config));
      setMessage("");
    } catch (error) {
      report(error);
    } finally {
      setLoading(false);
    }
  };
  const bundle = () => ({
    version: 1,
    module,
    config: JSON.parse(text) as RealConfig,
    ipModes,
  });
  const restore = (raw: string) => {
    const value = JSON.parse(raw);
    if (
      value.version !== 1 ||
      !device.catalog.some((item) => item.module === value.module) ||
      !value.config ||
      typeof value.config !== "object"
    )
      throw new Error("真实配置草稿格式不正确");
    const restored = parseEditor(JSON.stringify(value.config));
    if (!restored) throw new Error("真实配置草稿格式不正确");
    if (value.ipModes !== undefined && (!Array.isArray(value.ipModes) ||
      value.ipModes.length !== restored.vehicles.length ||
      value.ipModes.some((mode: unknown) => mode !== "auto" && mode !== "custom")))
      throw new Error("IP 模式草稿格式不正确");
    setModule(value.module);
    const modes = value.ipModes ?? inferVehicleIpModes(restored);
    setText(JSON.stringify(applyVehicleIpModes(restored, modes), null, 2));
    setIpModes(modes);
    setVehicleIds(
      restored.vehicles.map((vehicle) => vehicle.vehicle_id),
    );
    setMessage("已载入草稿；应用前由服务端重新校验");
  };
  return (
    <div className="configuration-body real-configuration">
      <div className="config-section">
        <h3>真实设备连接</h3>
        <p className="field-help">
          加载 Python 配置的内存副本；连接仅订阅动捕，授权与启动分别操作。
        </p>
        <div className="real-connection-state" role="status">
          <strong>
            {!device.available
              ? "本机服务未连接"
              : status?.connected
                ? "ROS 已连接"
                : "服务就绪 · ROS 未连接"}
          </strong>
          <span>{status?.armed ? "已授权实车控制" : "运动指令未授权"}</span>
        </div>
        <div className="action-pair">
          <button
            className="button secondary"
            disabled={
              !device.available || device.busy || dirty || status?.connected
            }
            onClick={() => void device.command("connect")}
          >
            <PlugZap size={14} />
            连接动捕
          </button>
          <button
            className="button secondary"
            disabled={!device.available || !status?.connected || device.busy}
            onClick={() => void device.command("disconnect")}
          >
            <Unplug size={14} />
            断开设备
          </button>
        </div>
        <button
          className="button primary full-width real-arm"
          disabled={
            !status?.connected ||
            status.armed ||
            device.busy ||
            !device.available ||
            status.mode === "estop" ||
            status.monitorOnly ||
            !status.bodies.every((body) => body.online)
          }
          onClick={() => void device.command("arm")}
        >
          授权实车控制
        </button>
        <p className="field-help">
          动捕 {status?.mocapTimeoutS ?? 0.5}s 过期或页面心跳{" "}
          {status?.leaseTimeoutS ?? 2}s 超时会停车并撤销授权。停止后需重新授权。
        </p>
        <p className="field-help">
          UDP 仅显示发送结果，现有底盘协议没有执行回执。软件急停通过 UDP
          发送停车指令。
        </p>
        {status?.monitorOnly && (
          <p className="field-help">当前服务为只读监测模式，不能授权运动。</p>
        )}
      </div>
      <div className="config-section">
        <label className="field">
          <span>Python 实验配置</span>
          <select
            aria-label="Python 实验配置"
            value={module}
            disabled={locked || !device.available}
            onChange={(event) => void select(event.target.value)}
          >
            {!module && <option value="">等待服务…</option>}
            {device.catalog.map((item) => (
              <option
                key={item.module}
                value={item.module}
                disabled={Boolean(item.error)}
              >
                {item.module}
                {item.error ? " · 无效" : ` · ${item.vehicleIds?.length} 车`}
              </option>
            ))}
          </select>
        </label>
        {config?.runtime && (
          <>
            <div className="real-config-name">
              {config.name} · {config.algorithm} · {config.control_space}
            </div>
            <label className="field real-field">
              <span>控制算法</span>
              <select
                aria-label="真实控制算法"
                value={config.algorithm}
                disabled={locked}
                onChange={(event) =>
                  setText(
                    JSON.stringify(
                      { ...config, algorithm: event.target.value },
                      null,
                      2,
                    ),
                  )
                }
              >
                {config.topology.adjacency_matrix ? (
                  <>
                    <option value="bearing">Bearing · 向量 PI</option>
                    <option value="bearing_projection">
                      Bearing · 投影矩阵
                    </option>
                  </>
                ) : (
                  <option value="subspace">Subspace · 矩阵权</option>
                )}
              </select>
            </label>
            <label className="field real-field">
              <span>
                {config.algorithm === "subspace"
                  ? "子空间反馈增益 k"
                  : config.algorithm === "bearing_projection"
                    ? "投影反馈增益"
                    : "编队比例增益 kp"}
              </span>
              <input
                aria-label="真实编队反馈增益"
                type="number"
                min="0"
                step="0.1"
                disabled={locked}
                value={
                  config.algorithm === "subspace"
                    ? (config.subspace_control?.k ?? 0)
                    : config.algorithm === "bearing_projection"
                      ? (config.formation_control?.projection_k_p ?? 0)
                      : (config.formation_control?.k_p ?? 0)
                }
                onChange={(event) =>
                  edit(
                    config.algorithm === "subspace"
                      ? "subspace_control"
                      : "formation_control",
                    config.algorithm === "subspace"
                      ? "k"
                      : config.algorithm === "bearing_projection"
                        ? "projection_k_p"
                        : "k_p",
                    Number(event.target.value),
                  )
                }
              />
            </label>
            <div className="field-grid">
              <label className="field">
                <span>控制频率 / Hz</span>
                <input
                  aria-label="真实控制频率"
                  type="number"
                  min="1"
                  max="200"
                  disabled={locked}
                  value={config.runtime.control_hz}
                  onChange={(e) =>
                    edit("runtime", "control_hz", Number(e.target.value))
                  }
                />
              </label>
              <label className="field">
                <span>速度上限 / m/s</span>
                <input
                  aria-label="真实速度上限"
                  type="number"
                  min="0.01"
                  max="0.3"
                  step="0.01"
                  disabled={locked}
                  value={config.runtime.command_speed_limit_mps}
                  onChange={(e) =>
                    edit(
                      "runtime",
                      "command_speed_limit_mps",
                      Number(e.target.value),
                    )
                  }
                />
              </label>
            </div>
            <label className="field real-field">
              <span>底盘控制器</span>
              <select
                aria-label="真实底盘控制器"
                disabled={locked}
                value={config.ground_vehicle_control?.controller_type ?? ""}
                onChange={(e) =>
                  edit(
                    "ground_vehicle_control",
                    "controller_type",
                    e.target.value,
                  )
                }
              >
                <option value="projected">projected</option>
                <option value="differential">differential</option>
                <option value="mecanum">mecanum</option>
              </select>
            </label>
            <RealParameterGroups
              configModule={module}
              config={config}
              locked={locked}
              onEdit={editPath}
            />
            <div className="real-vehicles" aria-busy={loading || device.busy}>
              {config.vehicles?.map((vehicle, index) => (
                <div key={index}>
                  <strong>{vehicle.vehicle_id}</strong>
                  <div className="real-vehicle-address-row">
                    <label className="field real-vehicle-id-field">
                      <span>车辆编号</span>
                      <input
                        aria-label={`槽位 ${index + 1} 车辆编号`}
                        aria-describedby="real-mapping-help"
                        aria-invalid={Boolean(mappingError) || undefined}
                        data-state={
                          mappingError ? "error" : loading || device.busy ? "loading" : !dirty ? "success" : undefined
                        }
                        disabled={locked}
                        value={vehicleIds[index] ?? vehicle.vehicle_id}
                        spellCheck={false}
                        onChange={(event) => {
                          const ids = config.vehicles.map((vehicle, i) =>
                            i === index ? event.target.value : vehicleIds[i] ?? vehicle.vehicle_id);
                          setVehicleIds(ids);
                          try {
                            const next = remapVehicleIds(config, ids.map((id) => id.trim()));
                            setText(JSON.stringify(applyVehicleIpModes(next, ipModes), null, 2));
                            setMappingError("");
                            setMessage("");
                          } catch (error) {
                            setMappingError((error as Error).message);
                          }
                        }}
                      />
                    </label>
                    <label className="field real-vehicle-id-field">
                      <span>底盘 IP</span>
                      <input
                        aria-label={`槽位 ${index + 1} 底盘 IP`}
                        disabled={locked}
                        readOnly={ipModes[index] === "auto"}
                        aria-invalid={ipModes[index] === "auto" && !automaticVehicleAddress(vehicle.vehicle_id) || undefined}
                        aria-describedby="real-mapping-help"
                        value={ipModes[index] === "auto"
                          ? automaticVehicleAddress(vehicle.vehicle_id) ?? ""
                          : vehicle.address}
                        placeholder={ipModes[index] === "auto" ? "自动生成" : "10.1.1.89"}
                        spellCheck={false}
                        onChange={(event) => editPath(["vehicles", index, "address"], event.target.value)}
                      />
                    </label>
                    <label className="real-custom-ip">
                      <input
                        type="checkbox"
                        aria-label={`槽位 ${index + 1} 自定义 IP`}
                        aria-describedby="real-mapping-help"
                        disabled={locked}
                        checked={ipModes[index] === "custom"}
                        onChange={(event) => {
                          const modes = [...ipModes];
                          modes[index] = event.target.checked ? "custom" : "auto";
                          setIpModes(modes);
                          setText(JSON.stringify(applyVehicleIpModes(config, modes), null, 2));
                        }}
                      />
                      <span>自定义 IP</span>
                    </label>
                  </div>
                  <code>UDP {config.runtime.udp_port}</code>
                  {config.algorithm !== "subspace" ? (
                    <label className="field real-role-field">
                      <span>机器人角色</span>
                      <select
                        aria-label={`${vehicle.vehicle_id} 真实角色`}
                        aria-describedby="real-role-help"
                        disabled={locked || !bearingRoles}
                        aria-invalid={!bearingRoles || undefined}
                        data-state={
                          !bearingRoles
                            ? "error"
                            : loading || device.busy
                              ? "loading"
                              : !dirty
                                ? "success"
                                : undefined
                        }
                        value={
                          bearingRoles
                            ? config.topology.leader_mask![index]
                              ? "leader"
                              : "follower"
                            : ""
                        }
                        onChange={(event) => {
                          try {
                            const next = changeBearingRole(
                              config,
                              vehicle.vehicle_id,
                              event.target.value as "leader" | "follower",
                            );
                            setText(JSON.stringify(next, null, 2));
                            setMessage("");
                          } catch (error) {
                            report(error);
                          }
                        }}
                      >
                        {!bearingRoles && (
                          <option value="">角色掩码无效</option>
                        )}
                        <option value="leader">Leader · 领航</option>
                        <option value="follower">Follower · 跟随</option>
                      </select>
                    </label>
                  ) : (
                    <span>{vehicle.role}</span>
                  )}
                </div>
              ))}
            </div>
            <p id="real-mapping-help" className="field-help" role={vehicleError ? "alert" : undefined}>
              {vehicleError || "IP 默认按编号自动生成，如 car9 → 10.1.1.89；勾选“自定义 IP”后可编辑地址。修改后统一校验并应用。"}
            </p>
            {config.algorithm !== "subspace" && (
              <p id="real-role-help" className="field-help">
                {!bearingRoles
                  ? "角色掩码无效，请在完整真实配置 JSON 中检查 leader_mask 的数量和布尔值。"
                  : "新设 Leader 默认使用零速度参考；已有参考保留，改为 Follower 后不参与 Leader 控制。断开设备后可编辑，点击下方按钮应用；不写回 Python 文件。"}
              </p>
            )}
            <p className="field-help">
              话题：{config.runtime.mocap_prefix}/车辆ID/pose 和 /twist。实验名称由 Python 模块定义。
            </p>
            <p className="field-help">
              拓扑按原始邻接矩阵或矩阵权边、阶段边与矩阵覆盖执行。子空间任务可在“任务运动设计”中编辑，Python 函数引用只读。
            </p>
            {!!config.topology?.stages?.length && (
              <div className="real-stage-table">
                {config.topology.stages.map((stage, index) => (
                  <div
                    key={index}
                    className={
                      status?.stage === index && !dirty ? "current" : ""
                    }
                  >
                    <span>阶段 {index + 1}</span>
                    <code>{stage.start_s}s</code>
                    <span>
                      {stage.active_edges.length} 边 ·{" "}
                      {stage.edge_overrides?.length ?? 0} 覆盖
                    </span>
                  </div>
                ))}
              </div>
            )}
          </>
        )}
        <details className="real-json-editor">
          <summary>完整真实配置 JSON</summary>
          <p className="field-help">
            直接对应 ExperimentConfig 字段。断开设备后可编辑；不修改磁盘上的
            CONFIG。$callable 项为只读引用。
          </p>
          <textarea
            aria-label="完整真实配置 JSON"
            value={text}
            spellCheck={false}
            disabled={locked}
            onChange={(e) => {
              const next = parseEditor(e.target.value);
              if (next && config) setIpModes((previous) => next.vehicles.map((vehicle, index) =>
                vehicle.address !== config.vehicles[index]?.address ? "custom" : previous[index] ?? "custom"));
              setText(e.target.value);
            }}
          />
        </details>
        {message && (
          <p className="field-help" role="status">
            {message}
          </p>
        )}
      </div>
      <div className="config-actions">
        <span className="draft-state">
          {!device.available
            ? "等待连接本机服务"
            : status?.connected
              ? "设备已连接，修改配置前请先断开。"
              : invalidVehicles
                ? "请修正车辆编号或 IP 设置后再应用配置。"
                : taskErrors.length
                  ? "请修正“任务运动设计”中的配置后再应用。"
                : module !== status?.configModule
                  ? "新配置尚未生效，点击下方“校验并应用真实配置”后切换。"
                  : dirty
                    ? "参数已修改，点击下方“校验并应用真实配置”后生效。"
                    : "当前配置已生效，可连接动捕。"}
        </span>
        <button
          className="button primary full-width"
          disabled={locked || !config || !device.available || invalidVehicles || taskErrors.length > 0}
          onClick={() => {
            if (config) void device.configure(module, config);
          }}
        >
          校验并应用真实配置
        </button>
        <div className="action-pair">
          <button
            className="button secondary"
            disabled={!config || invalidVehicles}
            onClick={() => {
              try {
                localStorage.setItem(STORAGE, JSON.stringify(bundle()));
                setMessage("真实配置草稿已保存到浏览器");
              } catch (error) {
                report(error);
              }
            }}
          >
            <Save size={13} />
            保存草稿
          </button>
          <button
            className="button secondary"
            disabled={locked}
            onClick={() => {
              try {
                const raw = localStorage.getItem(STORAGE);
                if (!raw) throw new Error("没有真实配置草稿");
                restore(raw);
              } catch (error) {
                report(error);
              }
            }}
          >
            载入草稿
          </button>
        </div>
        <div className="json-actions">
          <button
            className="text-button"
            disabled={locked}
            onClick={() => file.current?.click()}
          >
            <Upload size={13} />
            导入 JSON
          </button>
          <button
            className="text-button"
            disabled={!config || invalidVehicles}
            onClick={() => {
              try {
                const blob = new Blob([JSON.stringify(bundle(), null, 2)], {
                  type: "application/json",
                });
                const url = URL.createObjectURL(blob);
                const a = document.createElement("a");
                a.href = url;
                a.download = "swarm-lab-real-config.json";
                a.click();
                setTimeout(() => URL.revokeObjectURL(url), 1000);
              } catch (error) {
                report(error);
              }
            }}
          >
            <Download size={13} />
            导出 JSON
          </button>
        </div>
        <input
          ref={file}
          type="file"
          accept="application/json,.json"
          className="hidden-file"
          aria-label="导入真实配置文件"
          onChange={(event) => {
            const selected = event.target.files?.[0];
            if (selected) {
              if (selected.size > 1_000_000) {
                setMessage("配置文件超过 1 MB");
                return;
              }
              void selected.text().then(restore).catch(report);
            }
            event.target.value = "";
          }}
        />
      </div>
    </div>
  );
}
