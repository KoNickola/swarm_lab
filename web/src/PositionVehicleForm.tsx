import { ChevronDown } from "lucide-react";
import { positionVehicleAddress, positionVehicleModels, type PositionVehicleProfile } from "./storage";

export default function PositionVehicleForm({ id, profile, disabled, addressError, onChange }: {
  id: string;
  profile?: PositionVehicleProfile;
  disabled: boolean;
  addressError?: string;
  onChange: (profile: PositionVehicleProfile | null) => void;
}) {
  const messageId = `position-settings-message-${encodeURIComponent(id)}`;
  const controllerPending = Boolean(profile && profile.model !== "m5stack");
  const message = controllerPending ? "单车控制尚未接入" : addressError;
  return (
    <div className={`position-vehicle-settings ${profile?.model === "m5stack" ? "has-address" : ""}`}>
      <label className="field">
        <span>智能体型号</span>
        <span className="select-field">
          <select aria-label={`${id} 智能体型号`} value={profile?.model ?? ""} disabled={disabled}
            aria-describedby={controllerPending ? messageId : undefined}
            onChange={(event) => {
              const option = positionVehicleModels.find(({ id }) => id === event.target.value);
              onChange(option ? { model: option.id, settings: {} } : null);
            }}>
            <option value="">未设置</option>
            {positionVehicleModels.map(({ id, label }) => <option key={id} value={id}>{label}</option>)}
          </select>
          <ChevronDown size={13} aria-hidden="true" />
        </span>
      </label>
      {profile?.model === "m5stack" && (
        <label className="field">
          <span>底盘 IPv4</span>
          <input aria-label={`${id} 位置任务底盘 IPv4`} value={positionVehicleAddress(id, profile)}
            disabled={disabled} maxLength={15} spellCheck={false}
            aria-invalid={Boolean(addressError)} aria-describedby={addressError ? messageId : undefined}
            onChange={(event) => onChange({ model: "m5stack", settings: { address: event.target.value.trim() } })} />
        </label>
      )}
      {message && <p id={messageId} className="field-help" role="status">{message}</p>}
    </div>
  );
}
