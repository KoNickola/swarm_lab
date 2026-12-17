/* Hallmark · pre-emit critique: P4 H4 E4 S5 R5 V4 */
import { useRef } from "react";
import { ChevronDown } from "lucide-react";
import NumericInput from "./NumericInput";
import {
  defaultTimeFunction, evaluateTimeFunction, isPythonCoefficient, previewDuration, timeFunctionErrors,
  type TimeFunction, type TimeSegment,
} from "./timeFunctions";

type Props = {
  coefficients: unknown; count: number; locked: boolean; onChange: (value: unknown) => void;
  labels?: readonly string[]; help?: string;
};

function CurvePreview({ spec, label }: { spec: TimeFunction; label: string }) {
  if (timeFunctionErrors(spec).length) return null;
  const duration = previewDuration(spec);
  const samples = Array.from({ length: 401 }, (_, i) => evaluateTimeFunction(spec, duration * i / 400));
  if (!Number.isFinite(duration) || !samples.every(Number.isFinite)) return null;
  const bound = Math.max(0.001, ...samples.map(Math.abs));
  const y = (value: number) => 52 - value / bound * 38;
  const points = samples.map((value, i) => `${12 + i / 400 * 276},${y(value)}`).join(" ");
  return <figure className="time-preview">
    <svg viewBox="0 0 300 112" role="img" aria-label={`${label}时间函数预览`}>
      <path className="time-axis" d="M12 10V94M12 52H288" />
      <polyline className="time-curve" points={points} />
      <text x="16" y="16">{bound.toPrecision(3)}</text><text x="16" y="91">−{bound.toPrecision(3)}</text>
      <text x="12" y="108">0 s</text><text x="288" y="108" textAnchor="end">{Number(duration.toPrecision(4))} s</text>
    </svg>
    <figcaption>系数随时间变化{spec.kind === "segments" && spec.segments.at(-1)?.end_s === null ? " · 末段持续" : ""} · 预览不下发控制</figcaption>
  </figure>;
}

export default function TimeFunctionEditor({ coefficients, count, locked, onChange, labels, help }: Props) {
  // Keep source references available while this configuration's editor is mounted.
  const originals = useRef<unknown>(structuredClone(coefficients));
  const fixed = Array.isArray(coefficients);
  const change = (index: number, value: unknown) => {
    const next = fixed ? [...coefficients] : Array(count).fill(0);
    next[index] = value;
    onChange(next);
  };
  const number = (label: string, value: unknown, update: (v: number | null) => void, nullable = false) => (
    <label className="field real-parameter-field" key={label}><span>{label.replace(/^(?:模态 \d+|[XY] 速度)(?:时间段 \d+)?\s*/, "")}</span>
      <NumericInput aria-label={label} disabled={locked} step="any" value={typeof value === "number" ? value : null}
        placeholder={nullable ? label.includes("循环") ? "留空表示不循环" : "留空表示不限时" : undefined}
        nullable={nullable} onValueChange={update} />
    </label>
  );
  return <div className="time-function-editor">
    <p className="field-help">{help ?? "时间从实验有效控制的 0 s 起算。分段之间的空档返回 0；末段结束时间留空则持续运行。系数与模态向量相乘，实际速度受控制器限幅。"}</p>
    {!fixed ? <>
      <code className="task-callable">{JSON.stringify(coefficients)}</code>
      <button className="button secondary" disabled={locked} onClick={() => onChange(Array(count).fill(0))}>改用逐模态系数</button>
    </> : coefficients.map((value, index) => {
      const label = labels?.[index] ?? `模态 ${index + 1}`;
      const original = Array.isArray(originals.current) ? originals.current[index] : undefined;
      const source = isPythonCoefficient(original) ? original : isPythonCoefficient(value) ? value : undefined;
      const candidate = value && typeof value === "object" && "$time_function" in value ? value.$time_function
        : isPythonCoefficient(value) && value.$callable === source?.$callable ? source.$time_function ?? null : null;
      const spec = candidate as TimeFunction | null;
      const kind = typeof value === "number" ? "fixed" : spec?.kind ?? (isPythonCoefficient(value) ? "custom" : "invalid");
      const update = (next: TimeFunction) => change(index, { $time_function: next });
      const segmentUpdate = (i: number, patch: Partial<TimeSegment>) => {
        if (spec?.kind === "segments") update({ ...spec, segments: spec.segments.map((s, j) => j === i ? { ...s, ...patch } : s) });
      };
      return <details className="time-mode" key={index} open={index === 0 ? true : undefined}>
        <summary>{label} · {kind === "fixed" ? "固定系数" : kind === "custom" ? "自定义时间函数" : kind === "segments" ? "分段时间函数" : kind === "sine" ? "正弦函数" : "待修正"}</summary>
        <label className="field real-parameter-field"><span>系数类型</span>
          <span className="select-field time-function-select">
            <select aria-label={`${label}系数类型`} aria-invalid={kind === "invalid" || undefined} disabled={locked} value={kind}
              onChange={(e) => {
                const type = e.target.value;
                if (type === kind) return;
                change(index, type === "fixed" ? 0 : type === "custom" && source ? source : { $time_function: defaultTimeFunction(type as TimeFunction["kind"]) });
              }}>
              <option value="fixed">固定系数</option><option value="segments">分段时间函数</option><option value="sine">正弦函数</option>
              {source && !source.$time_function && <option value="custom">自定义时间函数</option>}
              {kind === "invalid" && <option value="invalid">无效配置，请重新选择</option>}
            </select>
            <ChevronDown size={16} aria-hidden="true" />
          </span>
        </label>
        {typeof value === "number" && number(`${label} 固定系数`, value, (v) => change(index, v ?? 0))}
        {kind === "custom" && <p className="field-help">此函数包含当前编辑器无法准确表示的表达式，已保留原实现。可选择分段或正弦来重新设计。</p>}
        {spec?.kind === "segments" && <>
          {number(`${label}循环周期 / s`, spec.repeat_s, (v) => update({ ...spec, repeat_s: v }), true)}
          {Array.isArray(spec.segments) && spec.segments.slice(0, 128).map((segment, s) => {
            if (!segment || typeof segment !== "object") return <p role="alert" key={s}>时间段格式无效，请在完整 JSON 中修正。</p>;
            const prefix = `${label}时间段 ${s + 1}`;
            return <section className="time-segment" key={s} aria-label={prefix}>
              <div className="time-segment-heading"><span>时间段 {s + 1}</span>
                <button className="text-button" aria-label={`${prefix}删除`} disabled={locked || spec.segments.length <= 1}
                  onClick={() => update({ ...spec, segments: spec.segments.filter((_, i) => i !== s) })}>删除</button>
              </div>
              <div className="time-segment-values">
                {number(`${prefix}开始 / s`, segment.start_s, (v) => segmentUpdate(s, { start_s: v ?? 0 }))}
                {number(`${prefix}结束 / s`, segment.end_s, (v) => segmentUpdate(s, { end_s: v }), s === spec.segments.length - 1)}
                {number(`${prefix}系数`, segment.value, (v) => segmentUpdate(s, { value: v ?? 0 }))}
              </div>
              <details className="time-segment-options" open={segment.curve !== "step" ? true : undefined}>
                <summary>{segment.curve === "step" ? "阶跃 · 无渐变" : `${segment.curve === "linear" ? "线性渐变" : "余弦平滑"} · ${typeof segment.ramp_s === "number" ? segment.ramp_s : "?"} s`}</summary>
                <div className="real-parameter-grid">
                  <label className="field real-parameter-field"><span>两端渐变曲线</span>
                    <span className="select-field time-function-select">
                      <select aria-label={`${prefix}渐变曲线`} value={segment.curve} disabled={locked}
                        onChange={(e) => segmentUpdate(s, { curve: e.target.value as TimeSegment["curve"], ...(e.target.value === "step" ? { ramp_s: 0 } : {}) })}>
                        <option value="step">阶跃</option><option value="linear">线性渐变</option><option value="cosine">余弦平滑</option>
                      </select>
                      <ChevronDown size={16} aria-hidden="true" />
                    </span>
                  </label>
                  {number(`${prefix}渐变 / s`, segment.ramp_s, (v) => segmentUpdate(s, { ramp_s: v ?? 0 }))}
                </div>
                <p className="field-help">每端各使用此渐变时长，最多为该段长度的一半；末段持续时只在入口渐变。</p>
              </details>
            </section>;
          })}
          <button className="button secondary" disabled={locked || !Array.isArray(spec.segments) || spec.segments.length >= 128 || spec.segments.at(-1)?.end_s === null}
            onClick={() => {
              const end = spec.segments.at(-1)?.end_s;
              const start = typeof end === "number" && Number.isFinite(end) ? end : 0;
              update({ ...spec, segments: [...spec.segments, { start_s: start, end_s: start + 3, value: 0, ramp_s: 0, curve: "step" }] });
            }}>添加时间段</button>
        </>}
        {spec?.kind === "sine" && <div className="real-parameter-grid">
          {([ ["start_s", "开始 / s"], ["end_s", "结束 / s"], ["offset", "偏置"], ["amplitude", "振幅"],
            ["period_s", "周期 / s"], ["phase_rad", "相位 / rad"] ] as const).map(([key, name]) =>
            number(`${label}${name}`, spec[key], (v) => update({ ...spec, [key]: v }), key === "end_s"))}
        </div>}
        {spec && <CurvePreview spec={spec} label={label} />}
        {source && <details className="time-source"><summary>配置来源 · {source.$callable.split(".").at(-1)}</summary>
          <code className="task-callable">{source.$callable}</code>
          <p className="field-help">{source.$time_function ? "已读取原函数的分段参数；未修改时继续使用原函数。" : "此引用保留配置中的原函数实现。"}</p>
        </details>}
        {source && <button className="text-button" disabled={locked || JSON.stringify(value) === JSON.stringify(original)}
          aria-label={`${label}恢复配置中的时间函数`} onClick={() => change(index, structuredClone(source))}>恢复配置中的时间函数</button>}
      </details>;
    })}
    {fixed && isPythonCoefficient(originals.current) && <button className="button secondary" disabled={locked}
      onClick={() => onChange(structuredClone(originals.current))}>恢复原 Python 向量函数</button>}
  </div>;
}
