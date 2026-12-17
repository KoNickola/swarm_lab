import { useEffect, useRef, useState, type FormEvent } from "react";

const errorPlotLabels = {
  bearing: "Bearing 误差与稳态分析",
  subspace_rms: "Subspace 全局约束误差",
  subspace_edges: "Subspace 逐边约束误差",
} as const;
type ErrorPlot = keyof typeof errorPlotLabels;
type PlotKind = "trajectory" | "trajectory_gif" | "state" | ErrorPlot;

const plotContentTypes: Record<string, string> = {
  png: "image/png", pdf: "application/pdf", svg: "image/svg+xml", gif: "image/gif",
};

export default function ReplayPlotPanel({ runId, frame, agents, time, sampleHz, analysisPlots = [] }: {
  runId: string | undefined;
  frame: string;
  agents: string[];
  time: number;
  sampleHz?: number;
  analysisPlots?: ErrorPlot[];
}) {
  const [selectedKind, setKind] = useState<PlotKind>();
  const kind = selectedKind ?? (agents.length ? "trajectory" : analysisPlots[0] ?? "trajectory");
  const [format, setFormat] = useState("png");
  const isErrorPlot = kind in errorPlotLabels;
  const animated = format === "gif";
  const defaultX = isErrorPlot ? "time (s)" : "X (m)";
  const defaultY = kind === "bearing" ? "error (deg)"
    : kind === "subspace_rms" ? "Normalized constraint error (RMS)"
    : kind === "subspace_edges" ? "Normalized constraint error" : "Y (m)";
  const at = useRef<HTMLInputElement>(null);
  const atDraft = useRef("");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const [result, setResult] = useState<{ url: string; name: string; format: string }>();
  const pending = useRef<AbortController | null>(null);
  const defaultGap = sampleHz ? Number((3 / sampleHz).toPrecision(3)) : null;
  const poseHint = "取目标时刻之前或恰好在该时刻的最近位姿。时间差超过此值时，该刚体标为缺测。";
  const lineHint = "相邻两次采样的时间差超过此值时，轨迹会在该处断开。";
  const gapHint = kind === "state" ? poseHint : kind === "trajectory" ? lineHint
    : "相邻采样超出此时间差时，轨迹会断开。单帧画面也会隐藏距离该帧过久的位姿。";
  useEffect(() => () => pending.current?.abort(), []);
  useEffect(() => () => { if (result) URL.revokeObjectURL(result.url); }, [result]);

  async function generate(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    if (!runId || pending.current) return;
    const fields = new FormData(event.currentTarget);
    if (!isErrorPlot && !fields.has("agent")) {
      setError("请至少勾选一个要绘制的刚体。");
      return;
    }
    const query = new URLSearchParams({ run: runId, frame, kind });
    for (const [key, value] of fields) {
      if (typeof value === "string" && value !== "") query.append(key, value);
    }
    const controller = new AbortController();
    pending.current = controller;
    setBusy(true);
    setError("");
    setResult(undefined);
    try {
      const response = await fetch(`/api/plot?${query}`, { signal: controller.signal });
      if (response.status === 404) {
        throw new Error("当前的 Web Bridge 不支持绘图。请重启 Swarm Lab 并刷新页面。");
      }
      if (!response.ok) {
        const details = await response.json().catch(() => null);
        throw new Error(details?.error ?? (response.status >= 500
          ? "无法连接绘图服务。请检查 Web Bridge 是否正在运行。"
          : `未能生成图表（HTTP ${response.status}）。`));
      }
      const format = query.get("format") ?? "png";
      const contentType = response.headers.get("Content-Type")?.split(";")[0].trim();
      if (contentType !== plotContentTypes[format]) {
        throw new Error("服务返回的文件格式与所选格式不符。请确认网页和 Web Bridge 版本一致。");
      }
      const blob = await response.blob();
      if (controller.signal.aborted) return;
      setResult({ url: URL.createObjectURL(blob), format, name: `${kind}.${format}` });
    } catch (failure) {
      if (!controller.signal.aborted) setError(failure instanceof Error ? failure.message : "未能生成图表。");
    } finally {
      if (!controller.signal.aborted) {
        pending.current = null;
        setBusy(false);
      }
    }
  }

  return (
    <section className="panel replay-plot" aria-label="绘图">
      <div className="panel-header"><h2>绘图</h2></div>
      {!runId || (!agents.length && !analysisPlots.length) ? <p className="replay-status">请在右侧选择一条含位置数据的记录。</p> : (
        <form className="plot-form" onSubmit={generate}>
          <div className="plot-fields">
            <label>图表类型<select value={kind} onChange={(event) => {
              const next = event.target.value as PlotKind;
              setKind(next);
              setFormat(next === "trajectory_gif" ? "gif" : "png");
            }}>
              {agents.length > 0 && <>
                <option value="trajectory">运动轨迹图</option>
                <option value="trajectory_gif">轨迹动画（GIF）</option>
                <option value="state">指定时刻状态图</option>
              </>}
              {analysisPlots.map((plot) => <option key={plot} value={plot}>{errorPlotLabels[plot]}</option>)}
            </select></label>
            <label>图表格式<select name="format" value={format} onChange={(event) => setFormat(event.target.value)}>
              {kind !== "trajectory_gif" && <>
                <option value="png">PNG</option><option value="pdf">PDF</option><option value="svg">SVG</option>
              </>}
              {(kind === "trajectory_gif" || isErrorPlot) && <option value="gif">GIF（动画）</option>}
            </select></label>
            <label>图表标题<input name="title" maxLength={160}
              placeholder={isErrorPlot ? "留空使用原图样式" : "留空使用默认标题"} /></label>
            <label>{kind === "bearing" ? "误差图 X 轴名称" : "X 轴名称"}
              <input key={defaultX} name="xlabel" maxLength={100} placeholder={defaultX} /></label>
            <label>{kind === "bearing" ? "误差图 Y 轴名称" : "Y 轴名称"}
              <input key={defaultY} name="ylabel" maxLength={100} placeholder={defaultY} /></label>
            <label>起始时间（秒）<input type="number" name="start_s" min="0" step="any" placeholder="记录起点" /></label>
            <label>结束时间（秒）<input type="number" name="end_s" min="0" step="any" placeholder="记录终点" /></label>
            {kind === "state" && (
              <div className="plot-cursor">
                <label>查看时刻（秒）<input ref={at} type="number" name="at_s" min="0" step="any"
                  defaultValue={atDraft.current} placeholder="默认使用起始时间"
                  onChange={(event) => {
                    if (!event.currentTarget.validity.badInput) atDraft.current = event.currentTarget.value;
                  }} /></label>
                <button type="button" className="button secondary" onClick={() => {
                  atDraft.current = time.toFixed(6);
                  if (at.current) at.current.value = atDraft.current;
                }}>填入当前回放时刻</button>
              </div>
            )}
            {animated && <>
              <label>播放速度（倍）<input type="number" name="speed" min="0.01" step="any" defaultValue="1" required /></label>
              <label>动画帧率（帧/秒）<input type="number" name="fps" min="0.01" max="50" step="any" defaultValue="20" required /></label>
              {kind === "trajectory_gif" && <label>保留轨迹时长（秒）<input type="number" name="trail_s" min="0" step="any" placeholder="留空保留全程轨迹" /></label>}
            </>}
          </div>
          {!isErrorPlot && <fieldset className="plot-agents">
            <legend>选择要绘制的刚体</legend>
            {agents.map((id) => <label key={id}><input type="checkbox" name="agent" value={id} defaultChecked /><span>{id}</span></label>)}
          </fieldset>}
          {kind === "bearing" && <small className="plot-field-hint">起止时间控制绘图范围，稳态统计使用整段实验。</small>}
          <details className="plot-advanced">
            <summary>绘图细节</summary>
            <div className="plot-fields">
              <label>分辨率（DPI）<input key={animated ? "animation" : "static"} type="number" name="dpi" min="50"
                max={animated ? 180 : 600} defaultValue={animated ? 120 : 300} /></label>
              <label>图例<select key={kind} name="legend" defaultValue={kind === "subspace_rms" ? "0" : "1"}>
                <option value="1">显示</option><option value="0">隐藏</option>
              </select></label>
              {!isErrorPlot && (
                <div className="plot-gap-field">
                  <label>允许的采样时间差（秒）
                    <input type="number" name="max_age_s" min="0" step="any"
                      aria-describedby="plot-gap-hint" placeholder={defaultGap === null ? "按采样频率计算" : `默认 ${defaultGap} 秒`} />
                  </label>
                  <small className="plot-field-hint" id="plot-gap-hint">{gapHint}</small>
                </div>
              )}
              {kind === "bearing" && <>
                <label>轨迹图 X 轴名称<input name="trajectory_xlabel" maxLength={100} placeholder="x (m)" /></label>
                <label>轨迹图 Y 轴名称<input name="trajectory_ylabel" maxLength={100} placeholder="y (m)" /></label>
              </>}
              {(["xlim", "ylim"] as const).map((axis) => {
                const axisLabel = `${kind === "bearing" ? "误差图 " : ""}${axis[0].toUpperCase()} 轴`;
                const unit = !isErrorPlot ? "（米）" : axis === "xlim" ? "（秒）" : kind === "bearing" ? "（度）" : "";
                return (
                  <label key={axis + (isErrorPlot ? kind : "")}>{axisLabel}范围{unit}
                    <span className="plot-axis-range">
                      <input aria-label={`${axisLabel}下限`} type="number" name={axis} step="any" placeholder="最小值" />
                      <input aria-label={`${axisLabel}上限`} type="number" name={axis} step="any" placeholder="最大值" />
                    </span>
                  </label>
                );
              })}
              <label>网格线<select name="grid"><option value="1">显示</option><option value="0">隐藏</option></select></label>
              {kind === "trajectory" && <label>起点和终点标记<select name="endpoints"><option value="1">显示</option><option value="0">隐藏</option></select></label>}
            </div>
          </details>
          <div className="recording-actions">
            <button className="button primary" disabled={busy}>{busy ? "正在生成图表…" : "生成图表"}</button>
            {result && <a className="button secondary" href={result.url} download={result.name}>下载 {result.format.toUpperCase()}</a>}
          </div>
          {error && <p role="alert">{error}</p>}
          {result && result.format !== "pdf" && <img className="plot-preview" src={result.url} alt="图表预览" />}
        </form>
      )}
    </section>
  );
}
