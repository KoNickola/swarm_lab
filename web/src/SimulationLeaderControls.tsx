import { useState } from "react";
import TimeFunctionEditor from "./TimeFunctionEditor";
import { coefficientErrors, type ModeCoefficient } from "./timeFunctions";

export default function SimulationLeaderControls({
  enabled, idle, locked, vehicleId, input, onEnable, onVelocity, onClear,
}: {
  enabled: boolean;
  idle: boolean;
  locked: boolean;
  vehicleId: string;
  input: ModeCoefficient[] | null | undefined;
  onEnable: (enabled: boolean) => void;
  onVelocity: (value: unknown) => void;
  onClear: () => void;
}) {
  const [velocity, setVelocity] = useState<unknown>(() => input ?? [0, 0]);
  const errors = coefficientErrors(velocity, 2);
  return <section className="simulation-leader-controls" aria-label="Subspace 领航跟随">
    <div className="simulation-leader-actions">
      <label className="real-check-field"><input type="checkbox" checked={enabled} disabled={!idle || locked}
        onChange={(event) => onEnable(event.target.checked)} /><span>启用领航跟随</span></label>
      {enabled && input !== undefined && <button type="button" className="button secondary small"
        disabled={locked} onClick={onClear}>将 {vehicleId} 恢复为跟随</button>}
    </div>
    {enabled && <>
      <p className="field-help">此模式停用 Zw。直接拖动智能体即可设为领航，松开后保持当前位置。也可为选中的智能体设置速度函数。</p>
      {vehicleId && <details className="time-mode">
        <summary>{vehicleId} · 领航速度函数{input === null ? " · 当前为拖动领航" : input ? " · 已应用" : ""}</summary>
        <TimeFunctionEditor coefficients={velocity} count={2} locked={locked} onChange={setVelocity}
          labels={["X 速度", "Y 速度"]} help="世界坐标系，单位 m/s。时间从本次实验有效控制的 0 s 起算，时间段之间速度为零。" />
        {errors.length > 0 && <p className="field-help" role="alert">{errors.join(" ")}</p>}
        <button type="button" className="button secondary small" disabled={locked || errors.length > 0}
          onClick={() => onVelocity(velocity)}>应用速度函数并设为领航</button>
      </details>}
    </>}
  </section>;
}
