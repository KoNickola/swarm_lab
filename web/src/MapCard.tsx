import { useRef, useState, type ComponentPropsWithoutRef, type ReactNode } from "react";
import { Crosshair, Eye, EyeOff, Focus, Layers3, Minus, MousePointer2, Plus } from "lucide-react";
import { DEFAULT_ARENA_LIMITS } from "./coordinates";
import IconButton from "./IconButton";
import MapView, { type MapHandle } from "./MapView";
import type { Layers } from "./types";

const layerItems: [keyof Layers, string][] = [
  ["axes", "坐标轴"],
  ["trails", "运动轨迹"],
  ["topology", "拓扑连线"],
  ["obstacles", "示例障碍物"],
  ["labels", "刚体标签"],
];

interface MapCardProps {
  map: ComponentPropsWithoutRef<typeof MapView>;
  sceneLabel: string;
  frameLabel: string;
  topologyLabel?: string;
  availableLayers?: readonly (keyof Layers)[];
  onViewChange: (view: "2d" | "3d") => void;
  onLayerChange: (layer: keyof Layers, enabled: boolean) => void;
  toolbarStart?: ReactNode;
  toolbarEnd?: ReactNode;
  stageContent?: ReactNode;
  /** Controls placed directly below the map stage, before its legend. */
  controls?: ReactNode;
  children?: ReactNode;
}

export default function MapCard({
  map, sceneLabel, frameLabel, topologyLabel, availableLayers,
  onViewChange, onLayerChange, toolbarStart, toolbarEnd, stageContent, controls, children,
}: MapCardProps) {
  const mapRef = useRef<MapHandle>(null);
  const [layersOpen, setLayersOpen] = useState(false);
  const { view, layers, arenaLimits = DEFAULT_ARENA_LIMITS } = map;
  const width = (arenaLimits.x * 2).toFixed(1);
  const height = (arenaLimits.y * 2).toFixed(1);

  return (
    <section className="map-panel panel" aria-label="空间视图">
      <div className="map-toolbar">
        <div className="map-title">
          <h2><Crosshair size={16} />空间视图</h2>
          <span className="map-dimension">{view === "2d" ? "PLANAR XY" : "SPATIAL XYZ"}</span>
        </div>
        <div className="map-toolbar-actions">
          {toolbarStart}
          <div className="segmented view-switch" role="group" aria-label="地图维度">
            <button className={view === "2d" ? "active" : ""} aria-pressed={view === "2d"}
              onClick={() => onViewChange("2d")}>2D</button>
            <button className={view === "3d" ? "active" : ""} aria-pressed={view === "3d"}
              onClick={() => onViewChange("3d")}>3D</button>
          </div>
          <div className="layer-control">
            <IconButton label="地图图层" aria-expanded={layersOpen}
              className={layersOpen ? "selected" : ""} onClick={() => setLayersOpen(!layersOpen)}>
              <Layers3 size={16} />
            </IconButton>
            {layersOpen && (
              <div className="layer-popover">
                {layerItems.filter(([key]) => !availableLayers || availableLayers.includes(key)).map(([key, label]) => (
                  <label key={key}>
                    <input type="checkbox" checked={layers[key]}
                      onChange={(event) => onLayerChange(key, event.target.checked)} />
                    {key === "topology" && topologyLabel ? topologyLabel : label}
                  </label>
                ))}
              </div>
            )}
          </div>
          {toolbarEnd}
        </div>
      </div>
      <div className="map-stage" onContextMenu={(event) => event.preventDefault()}>
        <MapView ref={mapRef} {...map} />
        <div className="map-scene-label">
          <span className="scene-live"><i />{sceneLabel}</span>
          <span>{frameLabel}</span>
        </div>
        <div className="map-coordinate-label">
          <span>X <i /> Y{view === "3d" && <> <i /> Z</>}</span>
          {map.showArena && <small>场地 {width} × {height} m</small>}
        </div>
        <div className="map-tools">
          <IconButton label="放大地图" onClick={() => mapRef.current?.zoom(1.2)}><Plus size={16} /></IconButton>
          <IconButton label="缩小地图" onClick={() => mapRef.current?.zoom(1 / 1.2)}><Minus size={16} /></IconButton>
          <span />
          <IconButton label="重置地图视角" onClick={() => mapRef.current?.fit()}><Focus size={16} /></IconButton>
          <IconButton label="显示/隐藏轨迹" aria-pressed={layers.trails}
            className={layers.trails ? "selected" : ""}
            onClick={() => onLayerChange("trails", !layers.trails)}>
            {layers.trails ? <Eye size={16} /> : <EyeOff size={16} />}
          </IconButton>
        </div>
        {stageContent}
      </div>
      {controls && <div className="map-control-strip">{controls}</div>}
      <div className="map-footer">
        <span>
          <MousePointer2 size={12} />
          {map.onDragBody ? "拖动机器人领航 · 拖动空白处调整视角 · 滚轮缩放"
            : view === "2d" ? "左键拖动平移 · 滚轮缩放" : "左键旋转 · Shift＋左键平移 · 滚轮缩放"}
        </span>
        <span>
          {layers.topology && <><i className="legend-edge" />拓扑连接</>}
          {layers.trails && <><i className="legend-trail" />运动轨迹</>}
        </span>
      </div>
      {children}
    </section>
  );
}
