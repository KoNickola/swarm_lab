import { useEffect, useRef, useState } from "react";
import { ChevronDown } from "lucide-react";
import type { RealConfig } from "./deviceSession";
import TimeFunctionEditor from "./TimeFunctionEditor";
import {
  changeTask, groupedTaskModes, insertTask, moveTask, newTaskNode, removeTask,
  taskAt, taskLabels, taskMotionErrors, taskRows, translationTaskModes,
  type TaskFeedback, type TaskKind, type TaskNode, type TaskPath,
} from "./taskMotion";

type Props = { config: RealConfig; locked: boolean; onEdit: (path: (string | number)[], value: unknown) => void };

export default function TaskMotionEditor({ config, locked, onEdit }: Props) {
  const control = config.subspace_control;
  const feedback = control.task_feedback;
  const modes = groupedTaskModes(config);
  const dimension = config.control_space === "spatial_xyz" ? 3 : 2;
  const [selection, setSelection] = useState<TaskPath>([]);
  const [adding, setAdding] = useState<TaskKind>("node_position");
  const [releaseText, setReleaseText] = useState("");
  const cache = useRef<{ task: TaskFeedback | null; coefficients: unknown }>({ task: null, coefficients: [] });
  const identity = config.name + JSON.stringify(config.vehicles.map((vehicle) => vehicle.vehicle_id));
  useEffect(() => {
    cache.current = { task: feedback ?? null, coefficients: control.coefficients ?? [] };
    setSelection([]);
  }, [identity]);
  useEffect(() => {
    if (feedback) cache.current.task = feedback;
    else cache.current.coefficients = control.coefficients ?? [];
  }, [JSON.stringify(feedback), JSON.stringify(control.coefficients)]);
  const rows = feedback?.program ? taskRows(feedback.program) : [];
  const validSelection = feedback?.program && taskAt(feedback.program, selection) ? selection : [];
  const selected = feedback?.program ? taskAt(feedback.program, validSelection) : undefined;
  useEffect(() => {
    const ids = Array.isArray(selected?.goal_ids) ? selected.goal_ids : [];
    const parsed = releaseText.split(/[,，]/).map((id) => id.trim()).filter(Boolean);
    if (JSON.stringify(parsed) !== JSON.stringify(ids)) setReleaseText(ids.join(", "));
  }, [JSON.stringify(selected?.goal_ids), JSON.stringify(validSelection)]);
  const selectedIndex = validSelection.at(-1) ?? -1;
  const siblings = feedback?.program ? taskAt(feedback.program, validSelection.slice(0, -1))?.children : undefined;
  const errors = taskMotionErrors(config);
  const updateFeedback = (patch: Partial<TaskFeedback>) => {
    if (feedback) onEdit(["subspace_control", "task_feedback"], { ...feedback, ...patch });
  };
  const updateNode = (patch: Partial<TaskNode>) => {
    if (feedback && selected)
      updateFeedback({ program: changeTask(feedback.program, validSelection, { ...selected, ...patch }) });
  };
  const number = (label: string, value: number | null | undefined, update: (value: number | null) => void,
    nullable = false, positive = false) => (
    <label className="field real-parameter-field" key={label}>
      <span>{label}</span>
      <input type="number" aria-label={label} disabled={locked} step="any"
        min={positive ? 0 : undefined}
        aria-invalid={positive && value !== null && (!Number.isFinite(value) || (value ?? 0) <= 0) || undefined}
        value={typeof value === "number" ? value : ""} placeholder={nullable ? "留空表示不限" : undefined}
        onChange={(event) => update(nullable && event.target.value === "" ? null : Number(event.target.value))} />
    </label>
  );
  const text = (label: string, value: string, update: (value: string) => void) => (
    <label className="field real-parameter-field"><span>{label}</span>
      <input aria-label={label} value={value} disabled={locked} onChange={(event) => update(event.target.value)} />
    </label>
  );
  const vehicle = (label: string, value: string | undefined, field: "node_id" | "source_id" | "target_id") => (
    <label className="field real-parameter-field"><span>{label}</span>
      <select aria-label={label} disabled={locked} value={value ?? ""} onChange={(event) => updateNode({ [field]: event.target.value })}>
        {!config.vehicles.some((v) => v.vehicle_id === value) && <option value={value ?? ""}>{value || "请选择车辆"}</option>}
        {config.vehicles.map((v) => <option key={v.vehicle_id} value={v.vehicle_id}>{v.vehicle_id}</option>)}
      </select>
    </label>
  );
  const vector = (label: string, value: number[] | undefined, update: (value: number[]) => void, axes = Array.from({ length: dimension }, (_, i) => i)) => (
    <div className="real-parameter-grid">
      {axes.map((axis, index) => number(label.includes(" / ")
        ? label.replace(" / ", ` ${"XYZ"[axis]} / `) : `${label} ${"XYZ"[axis]}`, value?.[index], (entry) => {
        const next = axes.map((_, i) => value?.[i] ?? 0);
        next[index] = entry ?? 0;
        update(next);
      }))}
    </div>
  );
  const isGoal = selected && ["node_position", "relative_position", "edge_length", "projected_distance"].includes(selected.kind);
  const toggle = (enabled: boolean) => {
    const next = structuredClone(control);
    if (enabled) {
      if (!modes.length) next.modes = translationTaskModes(config);
      next.coefficients = [];
      next.task_feedback = cache.current.task ?? {
        mode_speed_limit: 0.2, mode_acceleration_limit: 0.8, regularization: 0.000001,
        program: { kind: "sequence", children: [{ kind: "delay", seconds: 1 }] },
      };
    } else {
      const coefficients = cache.current.coefficients;
      next.task_feedback = null;
      next.coefficients = Array.isArray(coefficients)
        ? coefficients.length === modes.length ? coefficients : modes.map(() => 0)
        : coefficients as { $callable: string };
    }
    onEdit(["subspace_control"], next);
    setSelection([]);
  };
  return (
    <details className="real-parameter-group task-motion-editor">
      <summary><span>任务运动设计</span><ChevronDown size={16} aria-hidden="true" /></summary>
      <div className="real-parameter-content">
        <label className="real-check-field">
          <input type="checkbox" aria-label="启用闭环目标任务" checked={Boolean(feedback)} disabled={locked}
            onChange={(event) => toggle(event.target.checked)} />
          <span>启用闭环目标任务</span>
        </label>
        <p className="field-help">
          {modes.length ? `当前 ${modes.length} 个任务模态。` : "当前无任务模态，启用时创建整体平移模态。"}
          {feedback ? "按目标反馈驱动，目标使用动捕世界坐标。" : "按时间驱动，可直接编辑各模态的速度系数与时间段。"}
          修改随实验配置统一校验并应用。
        </p>
        {feedback && <>
          <div className="real-parameter-grid">
            {number("任务模态限速", feedback.mode_speed_limit, (value) => updateFeedback({ mode_speed_limit: value ?? 0 }), false, true)}
            {number("任务模态加速度上限", feedback.mode_acceleration_limit, (value) => updateFeedback({ mode_acceleration_limit: value ?? 0 }), false, true)}
            {number("任务正则化", feedback.regularization, (value) => updateFeedback({ regularization: value ?? 0 }), false, true)}
          </div>
          <div className="task-outline" role="group" aria-label="任务编排树">
            {rows.map(({ path, node }) => {
              const label = `${path.length ? path.map((i) => i + 1).join(".") : "根"} · ${taskLabels[node.kind] ?? node.kind}${node.id ? ` · ${node.id}` : ""}`;
              return <button key={path.join(".")} type="button" title={label} aria-label={`选择任务 ${label}`}
                aria-pressed={path.join(".") === validSelection.join(".")}
                style={{ paddingInlineStart: `calc(var(--space-xs) * ${1 + Math.min(path.length, 4)})` }}
                onClick={() => setSelection(path)}>{label}</button>;
            })}
          </div>
          <div className="task-add-row">
            <select aria-label="新增任务类型" disabled={locked || rows.length >= 256} value={adding}
              onChange={(event) => setAdding(event.target.value as TaskKind)}>
              {Object.entries(taskLabels).map(([kind, label]) => <option value={kind} key={kind}>{label}</option>)}
            </select>
            <button className="button secondary" disabled={locked || !feedback.program || rows.length >= 256}
              onClick={() => {
                const next = insertTask(feedback.program, validSelection, newTaskNode(adding, config, feedback.program));
                updateFeedback({ program: next.program });
                setSelection(next.path);
              }}>添加任务</button>
          </div>
          <div className="task-node-actions">
            {[-1, 1].map((delta) => <button className="button secondary" key={delta}
              disabled={locked || selectedIndex < 0 || selectedIndex + delta < 0 || selectedIndex + delta >= (siblings?.length ?? 0)}
              onClick={() => {
                updateFeedback({ program: moveTask(feedback.program, validSelection, delta) });
                setSelection([...validSelection.slice(0, -1), selectedIndex + delta]);
              }}>{delta < 0 ? "上移" : "下移"}</button>)}
            <button className="button secondary" disabled={locked || !selected} onClick={() => {
              updateFeedback({ program: removeTask(feedback.program, validSelection) });
              setSelection(validSelection.slice(0, -1));
            }}>删除任务</button>
          </div>
          {selected && <div className="task-node-fields" aria-label="所选任务参数">
            <label className="field real-parameter-field"><span>任务类型</span>
              <select aria-label="所选任务类型" value={selected.kind} disabled={locked}
                onChange={(event) => {
                  const kind = event.target.value as TaskKind;
                  const node = newTaskNode(kind, config, feedback.program);
                  if (node.children && selected.children) node.children = selected.children;
                  if (node.id && selected.id) node.id = selected.id;
                  updateFeedback({ program: changeTask(feedback.program, validSelection, node) });
                }}>
                {Object.entries(taskLabels).map(([kind, label]) => <option value={kind} key={kind}>{label}</option>)}
              </select>
            </label>
            {(selected.kind === "sequence" || selected.kind === "parallel") &&
              <p className="field-help">{selected.kind === "sequence" ? "按顺序完成子任务。" : "同时执行子任务，全部完成后继续。"}选中此组后添加任务可创建子项。</p>}
            {isGoal && <>
              {text("目标 ID", selected.id ?? "", (id) => updateNode({ id }))}
              {selected.kind === "node_position" ? <>
                {vehicle("目标车辆", selected.node_id, "node_id")}
                <label className="field real-parameter-field"><span>位置控制坐标轴</span>
                  <select aria-label="位置控制坐标轴" disabled={locked} value={Array.isArray(selected.axes) ? selected.axes.join(",") : ""}
                    onChange={(event) => {
                      const axes = event.target.value ? event.target.value.split(",").map(Number) : [];
                      const oldAxes = Array.isArray(selected.axes) && selected.axes.length ? selected.axes : Array.from({ length: dimension }, (_, i) => i);
                      const newAxes = axes.length ? axes : Array.from({ length: dimension }, (_, i) => i);
                      const oldTarget = Array.isArray(selected.target) ? selected.target : [];
                      updateNode({ axes, target: newAxes.map((axis) => oldTarget[oldAxes.indexOf(axis)] ?? 0) });
                    }}>
                    <option value="">全部坐标轴</option>
                    {Array.from({ length: (1 << dimension) - 2 }, (_, i) => i + 1).map((mask) => {
                      const axes = Array.from({ length: dimension }, (_, i) => i).filter((i) => mask & (1 << i));
                      return <option key={mask} value={axes.join(",")}>{axes.map((i) => "XYZ"[i]).join(" / ")}</option>;
                    })}
                  </select>
                </label>
                {vector("目标坐标 / m", Array.isArray(selected.target) ? selected.target : [],
                  (target) => updateNode({ target }), Array.isArray(selected.axes) && selected.axes.length ? selected.axes : undefined)}
              </> : <>
                <div className="real-parameter-grid">
                  {vehicle("起点车辆", selected.source_id, "source_id")}
                  {vehicle("终点车辆", selected.target_id, "target_id")}
                </div>
                {selected.kind === "relative_position"
                  ? vector("相对目标 / m", Array.isArray(selected.target) ? selected.target : [], (target) => updateNode({ target }))
                  : number("目标距离 / m", typeof selected.target === "number" ? selected.target : 0, (target) => updateNode({ target: target ?? 0 }), false, selected.kind === "edge_length")}
                {selected.kind === "projected_distance" && vector("投影轴", selected.axis, (axis) => updateNode({ axis }))}
              </>}
              <div className="real-parameter-grid">
                {([ ["gain", "目标反馈增益"], ["weight", "目标权重"], ["tolerance", "目标误差容差 / m"],
                  ["speed_tolerance", "目标速度容差 / m/s"], ["settle_s", "目标稳定时间 / s"],
                  ["max_rate", "目标最大变化率 / m/s"] ] as const).map(([key, label]) =>
                  number(label, selected[key], (value) => updateNode({ [key]: value ?? 0 }), false, true))}
                {number("目标超时 / s", selected.timeout_s, (timeout_s) => updateNode({ timeout_s }), true, true)}
              </div>
              <label className="real-check-field"><input type="checkbox" aria-label="目标完成后保持" disabled={locked}
                checked={selected.hold_after_completion ?? false} onChange={(event) => updateNode({ hold_after_completion: event.target.checked })} />
                <span>目标完成后保持</span></label>
            </>}
            {(selected.kind === "delay" || selected.kind === "hold") &&
              number("持续时间 / s", selected.seconds, (seconds) => updateNode({ seconds: seconds ?? 0 }), false, true)}
            {selected.kind === "hold" && <div className="real-parameter-grid">
              {number("驻留误差容差", selected.tolerance, (value) => updateNode({ tolerance: value ?? 0 }), false, true)}
              {number("驻留速度容差 / m/s", selected.speed_tolerance, (value) => updateNode({ speed_tolerance: value ?? 0 }), false, true)}
              {number("驻留超时 / s", selected.timeout_s, (timeout_s) => updateNode({ timeout_s }), true, true)}
            </div>}
            {selected.kind === "release" && text("释放目标 ID（逗号分隔）", releaseText,
              (value) => {
                setReleaseText(value);
                updateNode({ goal_ids: value.split(/[,，]/).map((id) => id.trim()).filter(Boolean) });
              })}
          </div>}
          {errors.length > 0 && <p className="field-help task-error" role="alert">{errors.join(" ")}</p>}
        </>}
        {!feedback && modes.length > 0 && <TimeFunctionEditor key={identity} coefficients={control.coefficients}
          count={modes.length} locked={locked} onChange={(value) => onEdit(["subspace_control", "coefficients"], value)} />}
        {!feedback && errors.length > 0 && <p className="field-help task-error" role="alert">{errors.join(" ")}</p>}
        {modes.length > 0 && <details className="task-modes">
          <summary>运动模态参数 · {modes.length} 个</summary>
          <p className="field-help">模态向量按车辆槽位排列；应用时检查约束零空间，系数和目标不能越过原构型自由度。</p>
          {modes.map((mode, m) => <details key={m}><summary>模态 {m + 1}</summary>
            {mode.map((entry, v) => <div key={v}>
              <p className="field-help">{config.vehicles[v]?.vehicle_id}</p>
              {vector(`模态 ${m + 1} ${config.vehicles[v]?.vehicle_id}`, entry, (value) => {
                const next = structuredClone(modes); next[m][v] = value;
                onEdit(["subspace_control", "modes"], next);
              })}
            </div>)}
          </details>)}
        </details>}
      </div>
    </details>
  );
}
