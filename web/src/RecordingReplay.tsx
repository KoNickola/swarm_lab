import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { Folder, FolderOpen, Pause, Play, StepBack, StepForward } from "lucide-react";
import IconButton from "./IconButton";
import MapCard from "./MapCard";
import ReplayPlotPanel from "./ReplayPlotPanel";
import ReplayBodySidebar, { type ReplayBody } from "./ReplayBodySidebar";
import { jsonRequest } from "./deviceSession";
import type { Layers, Point, RigidBody } from "./types";
import "./recordingReplay.css";

interface Recording {
  run_id: string;
  created_at: string;
  file_name?: string;
  recording_name?: string;
  topic_prefix?: string;
  streams?: { kind: string; source?: string }[];
  status: "completed" | "interrupted" | "legacy";
  duration_s?: number;
  sample_count?: number;
  sample_hz: number;
  analysis_plots?: ("bearing" | "subspace_rms" | "subspace_edges")[];
  storage_path?: { root: string; group: string | null; run: string };
}

type Pose = [time: number, id: string, frame: string, x: number, y: number, z: number, yaw: number,
  vx?: number, vy?: number];
interface Run {
  metadata: Recording;
  samples: Pose[];
}

const colors = ["#53d7ee", "#fac269", "#9df08b", "#bd9afa", "#ff8ca7"];
const formatDate = (date: string) => new Date(date).toLocaleString("zh-CN");
const recordingTitle = (record: Recording) => record.recording_name ?? record.file_name ?? "poses.csv";
const poseSource = (record?: Recording) =>
  record?.streams?.find((stream) => stream.kind === "pose.xy")?.source;

function simulationLabel(record: Recording) {
  const source = poseSource(record);
  if (source === "numerical") return "纯数值仿真录制";
  return source === "simulation" ? "平台仿真录制" : undefined;
}

function upperBound<T>(samples: T[], time: number, timestamp: (sample: T) => number) {
  let left = 0;
  let right = samples.length;
  while (left < right) {
    const middle = Math.floor((left + right) / 2);
    if (timestamp(samples[middle]) <= time) left = middle + 1;
    else right = middle;
  }
  return left;
}

function Player({ run, children, arenaLimits }: { run: Run | null; children: ReactNode; arenaLimits: Point }) {
  const showArena = Boolean(run && !simulationLabel(run.metadata) &&
    !(run.metadata.status === "legacy" && run.metadata.storage_path?.group?.includes("__simulation")));
  const frames = useMemo(() => {
    const grouped = new Map<string, Map<string, Pose[]>>();
    for (const pose of run?.samples ?? []) {
      const [, id, frame] = pose;
      if (!grouped.has(frame)) grouped.set(frame, new Map());
      const objects = grouped.get(frame)!;
      if (!objects.has(id)) objects.set(id, []);
      objects.get(id)!.push(pose);
    }
    return grouped;
  }, [run]);
  const duration = Math.max(run?.samples.at(-1)?.[0] ?? 0, run?.metadata.duration_s ?? 0);
  const [frame, setFrame] = useState(() => frames.keys().next().value ?? "");
  const [time, setTime] = useState(0);
  const [playFrom, setPlayFrom] = useState<number | null>(null);
  const playing = playFrom !== null;
  const [selectedId, setSelectedId] = useState("");
  const [view, setView] = useState<"2d" | "3d">("2d");
  const [layers, setLayers] = useState<Layers>({
    axes: true, trails: false, topology: false, obstacles: false, labels: true,
  });
  const sampledObjects = frames.get(frame);
  const hasSamples = Boolean(run?.samples.length);
  const frameTimes = useMemo(() => {
    const times = new Set<number>();
    for (const samples of sampledObjects?.values() ?? []) {
      for (const sample of samples) times.add(sample[0]);
    }
    return Array.from(times).sort((a, b) => a - b);
  }, [sampledObjects]);

  useEffect(() => {
    setFrame(frames.keys().next().value ?? "");
    setTime(run?.samples[0]?.[0] ?? 0);
    setPlayFrom(null);
    setSelectedId("");
  }, [run, frames]);
  const fitLimits = useMemo(() => {
    let xExtent = 0;
    let yExtent = 0;
    for (const samples of sampledObjects?.values() ?? []) {
      for (const [, , , x, y] of samples) {
        xExtent = Math.max(xExtent, Math.abs(x));
        yExtent = Math.max(yExtent, Math.abs(y));
      }
    }
    return { x: xExtent, y: yExtent };
  }, [sampledObjects]);

  useEffect(() => {
    if (playFrom === null) return;
    const started = performance.now() - playFrom * 1000;
    let timer = 0;
    const advance = () => {
      const next = Math.min(duration, (performance.now() - started) / 1000);
      setTime(next);
      if (next >= duration) setPlayFrom(null);
      else timer = requestAnimationFrame(advance);
    };
    timer = requestAnimationFrame(advance);
    return () => cancelAnimationFrame(timer);
  }, [playFrom, duration]);

  const gap = 3 / (run?.metadata.sample_hz ?? 20);
  const nextFrame = upperBound(frameTimes, time, (value) => value);
  const previousFrame = frameTimes[nextFrame - 1] === time ? nextFrame - 2 : nextFrame - 1;
  const seek = (value: number) => {
    setPlayFrom(null);
    setTime(value);
  };
  const bodies: RigidBody[] = [];
  const readings: ReplayBody[] = [];
  Array.from(sampledObjects ?? []).forEach(([id, poses], index) => {
    const color = colors[index % colors.length];
    const end = upperBound(poses, time, (pose) => pose[0]) - 1;
    const sample = poses[end];
    if (!sample || time - sample[0] > gap) {
      readings.push({ id, color });
      return;
    }
    const [sampleTime, , , x, y, z, yaw, vx, vy] = sample;
    readings.push({ id, color, reading: {
      time: sampleTime, x, y, z, yaw,
      speed: vx !== undefined && vy !== undefined ? Math.hypot(vx, vy) : undefined,
    } });
    let start = end;
    // Avoid drawing a line across a gap in the recording.
    while (start > 0 && end - start < 400 && poses[start][0] - poses[start - 1][0] <= gap) start--;
    bodies.push({
      id, x, y, z, yaw, color, role: "peer",
      vx: vx ?? 0, vy: vy ?? 0, online: true,
      trail: poses.slice(start, end + 1).map((pose) => ({ x: pose[3], y: pose[4] })),
    });
  });

  return (
    <>
      <ReplayBodySidebar key={run?.metadata.run_id} bodies={readings} selectedId={selectedId} onSelect={setSelectedId} />
      <MapCard
        map={{
          pointMasses: poseSource(run?.metadata) === "numerical",
          showArena, arenaLimits: showArena ? arenaLimits : undefined,
          bodies, selectedId, view, fitLimits, layers, edges: [], target: null, pickMode: false,
          onSelect: setSelectedId, onTarget: () => {},
        }}
        sceneLabel="回放场景"
        frameLabel={frame || (hasSamples ? "未标注" : "")}
        availableLayers={["axes", "trails", "labels"]}
        onViewChange={setView}
        onLayerChange={(key, checked) => setLayers((old) => ({ ...old, [key]: checked }))}
        toolbarStart={frames.size > 1 && (
          <select className="replay-coordinate-select" aria-label="回放坐标系" value={frame}
            onChange={(event) => { setFrame(event.target.value); setSelectedId(""); }}>
            {Array.from(frames.keys(), (name) => <option key={name} value={name}>{name || "未标注"}</option>)}
          </select>
        )}
        controls={<>
          <div className="replay-controls" role="group" aria-label="回放控制">
            <div className="replay-transport">
              <IconButton className="replay-play" label={playing ? "暂停" : "播放"} disabled={!hasSamples || duration === 0}
                onClick={() => setPlayFrom(playing ? null : time >= duration ? 0 : time)}>
                {playing ? <Pause aria-hidden="true" /> : <Play aria-hidden="true" />}
              </IconButton>
              <IconButton label="上一帧" disabled={previousFrame < 0}
                onClick={() => seek(frameTimes[previousFrame])}><StepBack aria-hidden="true" /></IconButton>
              <IconButton label="下一帧" disabled={nextFrame >= frameTimes.length}
                onClick={() => seek(frameTimes[nextFrame])}><StepForward aria-hidden="true" /></IconButton>
            </div>
            <input type="range" aria-label="回放进度" min={0} max={duration} step="any" value={time} disabled={!hasSamples || duration === 0}
              onChange={(event) => seek(Number(event.target.value))} />
            <output aria-live="off"><span>{time.toFixed(2)}</span> / {duration.toFixed(2)} s</output>
          </div>
          {run && bodies.length === 0 && (
            <p className="replay-status">{hasSamples ? "当前时刻在此坐标系中没有有效位姿。" : "此记录没有可回放的位姿。"}</p>
          )}
          {children}
        </>}
      />
      <ReplayPlotPanel key={JSON.stringify([run?.metadata.run_id, frame])} runId={run?.metadata.run_id}
        frame={frame} agents={Array.from(sampledObjects?.keys() ?? [])} time={time} sampleHz={run?.metadata.sample_hz}
        analysisPlots={run?.metadata.analysis_plots} />
    </>
  );
}

function RecordingFolder({ label, title, root = false, reveal, count, children }: {
  label: string;
  title?: string;
  root?: boolean;
  reveal: boolean;
  count?: number;
  children: ReactNode;
}) {
  const folder = useRef<HTMLDetailsElement>(null);
  useEffect(() => {
    if (reveal && folder.current) folder.current.open = true;
  }, [reveal]);
  return (
    <details ref={folder} className={root ? "recording-root" : "recording-group"}>
      <summary title={title}>
        {root ? <FolderOpen size={15} /> : <Folder size={15} />}
        <span>{label}</span>
        {count !== undefined && <small>{count}</small>}
      </summary>
      {children}
    </details>
  );
}

function RecordingTree({ runs, runId, onOpen }: {
  runs: Recording[];
  runId: string | null;
  onOpen: (id: string) => void;
}) {
  const roots = new Map<string, Map<string | null, Recording[]>>();
  for (const run of runs) {
    const root = run.storage_path?.root ?? "runs";
    const group = run.storage_path ? run.storage_path.group
      : run.status === "legacy" ? (run.recording_name ?? "历史轨迹") : "web_mocap";
    if (!roots.has(root)) roots.set(root, new Map());
    const groups = roots.get(root)!;
    if (!groups.has(group)) groups.set(group, []);
    groups.get(group)!.push(run);
  }

  const cards = (records: Recording[]) => (
    <ul className="recording-list">
      {records.map((item) => (
        <li key={item.run_id}>
          <button type="button" className="recording-card" aria-pressed={item.run_id === runId}
            onClick={() => onOpen(item.run_id)}>
            <strong>{recordingTitle(item)}</strong>
            <span>{formatDate(item.created_at)}</span>
            <span className="recording-card-meta">
              <span>{item.status === "legacy" ? "历史轨迹"
                : item.status === "interrupted" ? "记录不完整" : `${(item.duration_s ?? 0).toFixed(1)} s`}</span>
              {simulationLabel(item) ?? item.topic_prefix ?? item.file_name}
            </span>
            <small title={item.storage_path?.run}>{item.storage_path?.run ?? item.run_id.slice(-8)}</small>
          </button>
        </li>
      ))}
    </ul>
  );

  return <div className="recording-tree">
    {Array.from(roots, ([root, groups]) => (
      <RecordingFolder key={root} root reveal title={root} label={root.split(/[\/]/).filter(Boolean).at(-1) ?? root}>
        {Array.from(groups, ([group, records]) => group === null ? (
          <div key={root}>{cards(records)}</div>
        ) : (
          <RecordingFolder key={group} label={group} count={records.length}
            reveal={records.some((record) => record.run_id === runId)}>
            {cards(records)}
          </RecordingFolder>
        ))}
      </RecordingFolder>
    ))}
  </div>;
}

export default function RecordingReplay({ runId, onOpen, arenaLimits }: {
  runId: string | null;
  onOpen: (id: string | null) => void;
  arenaLimits: Point;
}) {
  const [runs, setRuns] = useState<Recording[]>([]);
  const [listError, setListError] = useState("");
  const [listLoading, setListLoading] = useState(true);
  const [revision, setRevision] = useState(0);
  const [detail, setDetail] = useState<{ id: string; run: Run | null; error: string } | null>(null);
  const [importing, setImporting] = useState(false);
  const [importError, setImportError] = useState("");
  const importInput = useRef<HTMLInputElement>(null);

  async function importRecording(files: File[]) {
    if (!files.length || importing) return;
    setImportError("");
    const manifestFile = files.find((file) => file.name === "manifest.json");
    const poseFile = files.find((file) => file.name.toLowerCase().endsWith(".csv"));
    if (files.length !== 2 || !manifestFile || !poseFile) {
      setImportError("请同时选择同一次录制的 manifest.json 和对应的位姿 CSV。");
      return;
    }
    const sizeLimit = 64 * 1024 * 1024;
    if (manifestFile.size + poseFile.size > sizeLimit) {
      setImportError("单次导入最多支持 64 MiB。");
      return;
    }
    setImporting(true);
    try {
      const [manifestText, csv] = await Promise.all([manifestFile.text(), poseFile.text()]);
      let manifest: unknown;
      try {
        manifest = JSON.parse(manifestText.replace(/^\ufeff/, ""));
      } catch {
        throw new Error("manifest.json 无法读取，请选择录制时生成的清单文件。");
      }
      const body = new Blob([JSON.stringify({ manifest, file_name: poseFile.name, csv })], {
        type: "application/json",
      });
      if (body.size > sizeLimit) throw new Error("单次导入最多支持 64 MiB。");
      const { token } = await jsonRequest<{ token: string }>("/api/session");
      const imported = await jsonRequest<{ run_id: string }>("/api/recordings/import", {
        method: "POST",
        headers: { "X-Swarm-Token": token, "X-Swarm-Client": crypto.randomUUID() },
        body,
      });
      onOpen(imported.run_id);
      setRevision((value) => value + 1);
    } catch (failure) {
      setImportError(failure instanceof Error ? failure.message : "未能导入回放文件。");
    } finally {
      setImporting(false);
    }
  }

  useEffect(() => {
    let current = true;
    setListLoading(true);
    setListError("");
    void jsonRequest<{ runs: Recording[] }>("/api/recordings").then((result) => {
      if (current) setRuns(result.runs);
    }).catch((failure: Error) => {
      if (current) setListError(failure.message);
    }).finally(() => {
      if (current) setListLoading(false);
    });
    return () => { current = false; };
  }, [revision]);

  useEffect(() => {
    setDetail(null);
    if (!runId) return;
    let current = true;
    void jsonRequest<Run>(`/api/recordings/${encodeURIComponent(runId)}`).then((run) => {
      if (current) setDetail({ id: runId, run, error: "" });
    }).catch((failure: Error) => {
      if (current) setDetail({ id: runId, run: null, error: failure.message });
    });
    return () => { current = false; };
  }, [runId, revision]);

  const selected = detail?.id === runId ? detail : null;
  const run = selected?.run ?? null;

  return (
    <main className="recording-replay" aria-label="位姿回放">
      <Player run={run} arenaLimits={arenaLimits}>
        {!runId && <p className="replay-status">从右侧记录列表选择一次录制。</p>}
        {runId && !selected && <p className="replay-status" role="status">正在读取录制…</p>}
        {selected?.error && <p className="replay-status" role="alert">{selected.error}</p>}
        {run && (
          <p className="replay-status replay-metadata">
            <strong>{recordingTitle(run.metadata)}</strong>
            <span>{formatDate(run.metadata.created_at)}</span>
            <span>{run.metadata.sample_hz} Hz</span>
            {simulationLabel(run.metadata) && <span>{simulationLabel(run.metadata)}</span>}
            <span>{run.metadata.status === "legacy" ? "历史轨迹" : run.metadata.status === "interrupted" ? "记录不完整" : "已保存"}</span>
          </p>
        )}
      </Player>
      <aside className="panel replay-sidebar" aria-label="回放数据">
        <div className="panel-header">
          <h2>回放数据</h2>
          <div className="recording-actions">
            <input ref={importInput} hidden type="file" multiple accept=".json,.csv"
              aria-label="选择录制清单和位姿 CSV" onChange={(event) => {
                const files = Array.from(event.target.files ?? []);
                event.target.value = "";
                void importRecording(files);
              }} />
            <button className="button secondary" disabled={importing}
              onClick={() => importInput.current?.click()}>{importing ? "正在导入…" : "导入文件"}</button>
            <button className="button secondary" disabled={listLoading}
              onClick={() => setRevision((value) => value + 1)}>刷新</button>
          </div>
        </div>
        {importError && <p role="alert">{importError}</p>}
        {listLoading && <p role="status">正在读取记录列表…</p>}
        {listError && <p role="alert">{listError}</p>}
        {!listLoading && !listError && runs.length === 0 && <p>暂无回放数据。可导入录制清单和对应的位姿 CSV。</p>}
        {runs.length > 0 && <RecordingTree runs={runs} runId={runId} onOpen={onOpen} />}
      </aside>
    </main>
  );
}
