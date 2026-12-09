import { useState, type CSSProperties } from "react";
import { Box, ChevronDown, Search } from "lucide-react";
import IconButton from "./IconButton";

export interface ReplayBody {
  id: string;
  color: string;
  reading?: {
    time: number;
    x: number;
    y: number;
    z: number;
    yaw: number;
    speed?: number;
  };
}

export default function ReplayBodySidebar({ bodies, selectedId, onSelect }: {
  bodies: ReplayBody[];
  selectedId: string;
  onSelect: (id: string) => void;
}) {
  const [query, setQuery] = useState("");
  const [collapsed, setCollapsed] = useState(new Set<string>());
  const filtered = bodies.filter(({ id }) => id.toLowerCase().includes(query.trim().toLowerCase()));

  return (
    <aside className="panel replay-bodies" aria-label="刚体设备">
      <div className="panel-header">
        <h2><Box size={16} />刚体设备 <span className="count-badge">{bodies.length}</span></h2>
      </div>
      <label className="search-box">
        <Search size={14} />
        <input aria-label="搜索回放刚体" placeholder="搜索刚体名称…" value={query}
          onChange={(event) => setQuery(event.target.value)} />
      </label>
      <div className="body-list">
        {filtered.map(({ id, color, reading }) => {
          const expanded = !collapsed.has(id);
          const detailsId = `replay-body-${encodeURIComponent(id)}`;
          return (
            <div key={id} className={`body-entry ${selectedId === id ? "is-selected" : ""}`}
              style={{ "--body-color": color } as CSSProperties}>
              <div className="body-entry-heading">
                <button className="body-card" aria-pressed={selectedId === id} aria-label={`选择回放刚体 ${id}`}
                  onClick={() => onSelect(id)}>
                  <span className="body-card-top">
                    <span className="body-identity-mark" aria-hidden="true" />
                    <strong title={id}>{id.split("/").pop()}</strong>
                  </span>
                  <span className={`body-row-status ${reading ? "" : "offline"}`}>
                    <i className="online-dot" aria-hidden="true" />
                    {reading ? "有效位姿" : "当前缺测"}
                  </span>
                </button>
                <IconButton label={`${expanded ? "折叠" : "展开"}刚体 ${id} 详情`}
                  aria-controls={detailsId} aria-expanded={expanded}
                  onClick={() => setCollapsed((previous) => {
                    const next = new Set(previous);
                    if (next.has(id)) next.delete(id);
                    else next.add(id);
                    return next;
                  })}>
                  <ChevronDown size={14} className={expanded ? "flipped" : undefined} />
                </IconButton>
              </div>
              <dl className="body-metrics" id={detailsId} hidden={!expanded} aria-label={`${id} 回放数据`}>
                {(["x", "y", "z"] as const).map((axis) => (
                  <div key={axis}><dt>{axis.toUpperCase()} <small>m</small></dt>
                    <dd>{reading?.[axis].toFixed(3) ?? "—"}</dd></div>
                ))}
                <div><dt>航向 <small>°</small></dt><dd>{reading ? (reading.yaw * 180 / Math.PI).toFixed(1) : "—"}</dd></div>
                <div><dt>平面速度 <small>m/s</small></dt><dd>{reading?.speed?.toFixed(3) ?? "—"}</dd></div>
                <div><dt>采样时刻 <small>s</small></dt><dd>{reading?.time.toFixed(3) ?? "—"}</dd></div>
              </dl>
            </div>
          );
        })}
        {filtered.length === 0 && <div className="empty-state">
          {bodies.length ? "没有匹配的刚体" : "当前记录没有可显示的刚体"}
        </div>}
      </div>
    </aside>
  );
}
