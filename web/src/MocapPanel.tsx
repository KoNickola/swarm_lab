import { useEffect, useState } from "react";
import { ChevronDown, PlugZap, Radio, Unplug } from "lucide-react";
import type { DeviceSession } from "./deviceSession";

export default function MocapPanel({ device }: { device: DeviceSession }) {
  const { status } = device;
  const [version, setVersion] = useState<1 | 2>(1);
  const [prefix, setPrefix] = useState("/vrpn_client_node");
  const savedPrefix = status?.mocap?.topicPrefix ?? status?.config.runtime.mocap_prefix;
  const savedVersion = status?.rosVersion ?? 1;
  useEffect(() => {
    setVersion(savedVersion);
    setPrefix(savedPrefix ?? "/vrpn_client_node");
  }, [savedVersion, savedPrefix]);

  const locked = !device.available || device.busy || status?.connected;
  const bodies = status?.mocap?.bodies ?? status?.bodies ?? [];
  const rates = bodies.flatMap(({ online, poseHz }) => online && poseHz != null ? [poseHz] : []);
  const lowestRate = Math.min(...rates).toFixed(1);
  const highestRate = Math.max(...rates).toFixed(1);
  const rateLabel = rates.length === 0 ? "等待数据"
    : lowestRate === highestRate ? `${lowestRate} Hz` : `${lowestRate}–${highestRate} Hz`;

  return (
    <section className="mocap-panel" aria-labelledby="mocap-heading">
      <div className="mocap-heading">
        <h2 id="mocap-heading"><Radio size={16} /> 动捕连接</h2>
        <span role="status">
          {!device.available ? "本机服务未连接" : status?.connected
            ? `ROS ${savedVersion} 已连接 · ${bodies.filter((body) => body.online).length}/${bodies.length} 在线`
            : "动捕未连接"}
        </span>
        {device.available && status?.connected && (
          <span title="按最近 2 秒内收到的刚体位姿消息估算。多个刚体频率不同时显示范围。">
            动捕帧率 {rateLabel}
          </span>
        )}
      </div>
      <form className="mocap-fields" onSubmit={(event) => {
        event.preventDefault();
        if (!locked) void device.command("connect", { rosVersion: version, topicPrefix: prefix, discover: true });
      }}>
        {!status?.connected && (
          <>
            <label className="field">
              <span>ROS 版本</span>
              <span className="mocap-version-select">
                <select value={version} disabled={locked}
                  onChange={(event) => setVersion(event.target.value === "2" ? 2 : 1)}>
                  <option value={1}>ROS 1</option>
                  <option value={2}>ROS 2</option>
                </select>
                <ChevronDown size={14} aria-hidden="true" />
              </span>
            </label>
            <label className="field mocap-prefix-field">
              <span>首选动捕话题前缀</span>
              <input value={prefix} disabled={locked} required onChange={(event) => setPrefix(event.target.value)} />
            </label>
          </>
        )}
        <div className="mocap-actions">
          {status?.connected ? (
            <button type="button" className="button secondary" disabled={!device.available || device.busy}
              onClick={() => void device.command("disconnect")}>
              <Unplug size={14} /> 断开设备
            </button>
          ) : (
            <button className="button primary" disabled={locked}>
              <PlugZap size={14} /> 连接动捕
            </button>
          )}
        </div>
      </form>
    </section>
  );
}
