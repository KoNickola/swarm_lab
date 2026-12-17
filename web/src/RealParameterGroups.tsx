import type { ReactNode } from "react";
import { ChevronDown } from "lucide-react";
import type { RealConfig } from "./deviceSession";
import { PidFormula } from "./ControlFormula";
import TaskMotionEditor from "./TaskMotionEditor";
import NumericInput from "./NumericInput";

type Path = (string | number)[];
type FieldSpec = {
  label: string;
  path: Path;
  type?: "number" | "text" | "checkbox" | "select";
  min?: number;
  max?: number;
  step?: number | "any";
  nullable?: boolean;
  readOnly?: boolean;
  options?: { value: string; label: string }[];
};
type Props = {
  configModule: string;
  config: RealConfig;
  locked: boolean;
  onEdit: (path: Path, value: unknown) => void;
};

function valueAt(config: RealConfig, path: Path): unknown {
  return path.reduce<unknown>(
    (value, key) =>
      value !== null && typeof value === "object"
        ? (value as Record<string | number, unknown>)[key]
        : undefined,
    config,
  );
}

function Group({ title, children }: { title: string; children: ReactNode }) {
  return (
    <details className="real-parameter-group">
      <summary>
        <span>{title}</span>
        <ChevronDown size={16} aria-hidden="true" />
      </summary>
      <div className="real-parameter-content">{children}</div>
    </details>
  );
}

function Field({ config, locked, onEdit, ...spec }: Props & FieldSpec) {
  const value = valueAt(config, spec.path);
  const type = spec.type ?? "number";
  const known =
    type === "checkbox"
      ? typeof value === "boolean"
      : type === "number"
        ? typeof value === "number" || (spec.nullable && value === null)
        : typeof value === "string";
  const disabled = locked || !known || spec.readOnly;
  const invalid =
    type === "number" &&
    typeof value === "number" &&
    (!Number.isFinite(value) ||
      (spec.min !== undefined && value < spec.min) ||
      (spec.max !== undefined && value > spec.max));
  const common = {
    "aria-label": spec.label,
    disabled,
    "data-config-path": spec.path.join("."),
  };
  if (type === "checkbox")
    return (
      <label className="real-check-field">
        <input
          {...common}
          type="checkbox"
          checked={value === true}
          onChange={(event) => onEdit(spec.path, event.target.checked)}
        />
        <span>{spec.label}</span>
      </label>
    );
  return (
    <label className="field real-parameter-field">
      <span>{spec.label}</span>
      {type === "select" ? (
        <select
          {...common}
          value={typeof value === "string" ? value : ""}
          onChange={(event) => onEdit(spec.path, event.target.value)}
        >
          {spec.options?.map((option) => (
            <option key={option.value} value={option.value}>
              {option.label}
            </option>
          ))}
        </select>
      ) : type === "number" ? (
        <NumericInput
          {...common}
          value={typeof value === "number" ? value : null}
          min={spec.min}
          max={spec.max}
          step={spec.step ?? "any"}
          nullable={spec.nullable}
          aria-invalid={invalid || undefined}
          placeholder={
            !known ? "配置中未定义" : spec.nullable ? "留空表示不限" : undefined
          }
          onValueChange={(number) => onEdit(spec.path, number)}
        />
      ) : (
        <input
          {...common}
          type="text"
          value={typeof value === "string" ? value : ""}
          placeholder={!known ? "配置中未定义" : undefined}
          onChange={(event) => onEdit(spec.path, event.target.value)}
        />
      )}
    </label>
  );
}

/** Edit the selected controller's existing PID object without replacing other controllers. */
function PidFields({
  prefix,
  path,
  allowOutput = true,
  ...props
}: Props & {
  prefix: string;
  path: Path;
  allowOutput?: boolean;
}) {
  const fields: FieldSpec[] = [
    { label: `${prefix} Kp`, path: [...path, "kp"] },
    { label: `${prefix} Ki`, path: [...path, "ki"] },
    { label: `${prefix} Kd`, path: [...path, "kd"] },
    { label: `${prefix} 积分限幅`, path: [...path, "integral_limit"], min: 0 },
    {
      label: `${prefix} 积分窗口 / s`,
      path: [...path, "integral_window_s"],
      min: 0.001,
    },
    ...(allowOutput
      ? [
          {
            label: `${prefix} 输出限幅`,
            path: [...path, "output_limit"],
            min: 0,
            nullable: true,
          },
        ]
      : []),
  ];
  return (
    <div className="real-parameter-grid">
      {fields.map((field) => (
        <Field key={field.label} {...props} {...field} />
      ))}
    </div>
  );
}

export default function RealParameterGroups({ numerical, ...props }: Props & { numerical: boolean }) {
  const { config } = props;
  const controller = config.ground_vehicle_control.controller_type;
  const pidKey =
    controller === "projected"
      ? "projected_speed_pid"
      : controller === "mecanum"
        ? "mecanum_speed_pid"
        : "speed_pid";
  const numeric = (
    section: string,
    fields: {
      key: string;
      label: string;
      min?: number;
      max?: number;
      nullable?: boolean;
      step?: number;
    }[],
  ) => (
    <div className="real-parameter-grid">
      {fields.map(({ key, ...field }) => (
        <Field key={key} {...props} {...field} path={[section, key]} />
      ))}
    </div>
  );
  const check = (label: string, path: Path, readOnly = false) => (
    <Field
      {...props}
      label={label}
      path={path}
      type="checkbox"
      readOnly={readOnly}
    />
  );
  const telemetryFields: FieldSpec[] = [
    {
      label: "记录频率 / Hz",
      path: ["runtime", "telemetry", "record_hz"],
      min: 0.001,
    },
    {
      label: "落盘间隔 / s",
      path: ["runtime", "telemetry", "record_flush_interval_s"],
      min: 0.001,
    },
    {
      label: "终端输出频率 / Hz",
      path: ["runtime", "telemetry", "console_hz"],
      min: 0.001,
    },
    {
      label: "实时绘图频率 / Hz",
      path: ["runtime", "telemetry", "live_plot_hz"],
      min: 0.001,
    },
  ];
  return (
    <div className="real-parameter-groups" aria-label="其他常用实验参数">
      <p className="field-help">
        其他常用参数按需展开，初值均来自所选 Python 配置；与完整 JSON 同步。
      </p>
      <Group title="实验运行">
        {numerical ? (
          <label className="field real-parameter-field">
            <span>实验持续时长 / s</span>
            <input aria-label="实验持续时长 / s" value="无限制" readOnly />
          </label>
        ) : (
          <>
            <Field
              {...props}
              label="实验持续时长 / s"
              path={["runtime", "duration_s"]}
              min={0.001}
              nullable
            />
            <p className="field-help">留空持续运行。配置时长仅作用于编队实验。</p>
          </>
        )}
        {check(
          "反馈丢失停车（网页实验固定启用）",
          ["runtime", "stop_on_loss_of_mocap"],
          true,
        )}
      </Group>
      <Group
        title={
          config.algorithm === "subspace" ? "子空间与拓扑" : "编队算法参数"
        }
      >
        {config.algorithm === "subspace" ? (
          <>
            <Field
              {...props}
              label="拓扑循环周期 / s"
              path={["topology", "repeat_period_s"]}
              min={0.001}
              nullable
            />
            <p className="field-help">
              留空不循环。当前 {config.topology.edges?.length ?? 0} 条候选边、
              {config.topology.stages?.length ?? 0}{" "}
              个阶段；矩阵与偏置在完整 JSON 中保留，模态与目标在“任务运动设计”中编辑，函数引用只读。
            </p>
          </>
        ) : (
          <>
            <Field
              {...props}
              label="Bearing 向量模式"
              path={["formation_control", "bearing_mode"]}
              type="select"
              options={[
                { value: "bearing_only", label: "bearing_only · 单位方向" },
                { value: "bearing_based", label: "bearing_based · 原始向量" },
              ]}
            />
            {config.algorithm === "bearing" &&
              numeric("formation_control", [
                { key: "k_i", label: "编队积分增益 Ki", min: 0 },
                { key: "integral_limit", label: "编队积分限幅", min: 0 },
                {
                  key: "integral_window_s",
                  label: "编队积分窗口 / s",
                  min: 0.001,
                },
              ])}
            {numeric("formation_control", [
              { key: "output_limit", label: "编队逐轴输出限幅", min: 0.001 },
            ])}
            {check("Leader 叠加编队修正", [
              "formation_control",
              "leader_bearing_enabled",
            ])}
            {check("启用角误差滞环死区", [
              "formation_control",
              "bearing_deadband_enabled",
            ])}
            {numeric("formation_control", [
              {
                key: "bearing_deadband_enter_deg",
                label: "死区进入角 / °",
                min: 0,
              },
              {
                key: "bearing_deadband_exit_deg",
                label: "死区退出角 / °",
                min: 0,
              },
            ])}
          </>
        )}
      </Group>
      {config.algorithm === "subspace" && <TaskMotionEditor key={props.configModule} {...props} />}
      <Group title="底盘通信">
        {numeric("runtime", [
          {
            key: "udp_port",
            label: "底盘 UDP 端口",
            min: 1,
            max: 65535,
            step: 1,
          },
          { key: "udp_timeout_s", label: "UDP 超时 / s", min: 0.001, max: 0.5 },
        ])}
        {config.vehicles.map((vehicle, index) => (
          <Field
            key={vehicle.vehicle_id}
            {...props}
            label={`${vehicle.vehicle_id} 底盘 IPv4`}
            path={["vehicles", index, "address"]}
            type="text"
          />
        ))}
      </Group>
      <Group title="底盘控制与 PID">
        <p className="field-help">
          当前 {controller} 控制器，仅展示该控制器实际使用的 PID。
        </p>
        <PidFormula controller={controller} />
        {numeric("ground_vehicle_control", [
          ...(controller !== "mecanum"
            ? [{ key: "track_width_m", label: "底盘轨距 / m", min: 0.001 }]
            : []),
          ...(controller === "projected"
            ? [
                {
                  key: "projected_lookahead_m",
                  label: "投影前视距离 / m",
                  min: 0.001,
                },
                {
                  key: "projected_max_yaw_rate_rps",
                  label: "最大角速度 / rad/s",
                  min: 0.001,
                },
              ]
            : []),
          { key: "wheel_command_min", label: "轮速指令下限" },
          { key: "wheel_command_max", label: "轮速指令上限" },
        ])}
        <Field
          {...props}
          label="底盘物理速度上限 / m/s"
          path={["ground_vehicle_control", "max_speed_mps"]}
          readOnly
        />
        <h4>速度 PID</h4>
        <PidFields
          {...props}
          prefix="底盘速度 PID"
          path={["ground_vehicle_control", pidKey]}
        />
        {controller === "differential" && (
          <>
            <h4>航向 PID</h4>
            <PidFields
              {...props}
              prefix="底盘航向 PID"
              path={["ground_vehicle_control", "heading_pid"]}
            />
          </>
        )}
      </Group>
      <Group title="位置闭环 PID">
        <p className="field-help">
          用于 Leader 位置参考及点选、复位的 XY 位置闭环；平台仿真和真实实验的输出共享实验速度上限。
        </p>
        <PidFormula />
        <PidFields
          {...props}
          prefix="位置闭环 PID"
          path={["leader_position_pid"]}
          allowOutput={false}
        />
      </Group>
      <Group title="避障参数">
        {check("启用人工势场避障", ["obstacle_avoidance", "enabled"])}
        {check("启用车间排斥", ["obstacle_avoidance", "avoid_other_vehicles"])}
        {numeric("obstacle_avoidance", [
          { key: "vehicle_radius_m", label: "车辆半径 / m", min: 0 },
          {
            key: "influence_distance_m",
            label: "排斥影响距离 / m",
            min: 0.001,
          },
          { key: "repulsive_gain", label: "排斥增益", min: 0 },
          {
            key: "min_distance_epsilon_m",
            label: "最小计算距离 / m",
            min: 0.001,
          },
        ])}
        <p className="field-help">
          仅避障开关启用时生效；静态障碍物坐标在完整 JSON 中编辑。
        </p>
      </Group>
      <Group title="数据记录与输出">
        {check("保存实验数据", ["runtime", "telemetry", "record_enabled"])}
        {check("启用终端输出", ["runtime", "telemetry", "console_enabled"])}
        {check("启用独立实时绘图窗口", [
          "runtime",
          "telemetry",
          "live_plot_enabled",
        ])}
        <div className="real-parameter-grid">
          {telemetryFields.map((field) => (
            <Field key={field.label} {...props} {...field} />
          ))}
        </div>
        <Field
          {...props}
          label="实验记录根目录（Python 定义）"
          path={["runtime", "telemetry", "record_root"]}
          type="text"
          readOnly
        />
        <p className="field-help">
          网页仿真通过地图下方的录制栏保存位姿。「保存实验数据」适用于真实实验和 Python 命令行。
        </p>
        <p className="field-help">
          独立绘图窗口需要服务端图形环境；关闭不影响网页地图。
        </p>
      </Group>
    </div>
  );
}
