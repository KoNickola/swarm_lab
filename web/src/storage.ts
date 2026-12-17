import { automaticVehicleAddress } from "./configVehicles";
import { arenaHalfExtents } from "./coordinates";
import type { InitialPosePreset, Point } from "./types";

const PRESET_KEY = "swarm-lab-position-presets:v1";

const object = (value: unknown): value is Record<string, unknown> =>
  !!value && typeof value === "object" && !Array.isArray(value);
const finite = (value: unknown, min: number, max: number): value is number =>
  typeof value === "number" &&
  Number.isFinite(value) &&
  value >= min &&
  value <= max;
const text = (value: unknown): value is string =>
  typeof value === "string" && value.trim().length > 0 && value.length <= 100;

export function validatePositionPreset(
  value: unknown,
  limit: number | Point,
): asserts value is InitialPosePreset {
  if (
    !object(value) ||
    !text(value.id) ||
    !text(value.name) ||
    !text(value.frame) ||
    !Array.isArray(value.positions) ||
    !value.positions.length ||
    value.positions.length > 100
  )
    throw new Error("初始位置方案格式无效");
  const ids = new Set();
  const { x: xLimit, y: yLimit } = arenaHalfExtents(limit);
  for (const p of value.positions) {
    if (
      !object(p) ||
      !text(p.vehicleId) ||
      ids.has(p.vehicleId) ||
      !finite(p.x, -xLimit, xLimit) ||
      !finite(p.y, -yLimit, yLimit) ||
      !finite(p.yaw, -Math.PI, Math.PI)
    )
      throw new Error(limit === Infinity
        ? "初始位置和航向必须有效，且车辆 ID 不重复"
        : "初始位置必须位于场地内，且车辆 ID 不重复");
    ids.add(p.vehicleId);
  }
}
export function loadPresets(storage: Pick<Storage, "getItem">): InitialPosePreset[] {
  const read = (key: string) => {
    try {
      return JSON.parse(storage.getItem(key) ?? "null") as unknown;
    } catch {
      return null;
    }
  };
  const presets = (value: unknown): InitialPosePreset[] =>
    Array.isArray(value) ? value.filter((item): item is InitialPosePreset => {
      try {
        validatePositionPreset(item, Infinity);
        return true;
      } catch {
        return false;
      }
    }) : [];

  const saved = read(PRESET_KEY);
  if (Array.isArray(saved)) return presets(saved);
  // Preserve user-captured positions from both former stores.
  const legacy = read("swarm-lab-ui:v1");
  const previous = [
    ...presets(read("swarm-lab-real-presets:v1")),
    ...presets(object(legacy) ? legacy.presets : []).filter((preset) => !preset.id.startsWith("initial-")),
  ];
  const merged = new Map<string, InitialPosePreset>();
  for (const preset of previous) {
    if (!merged.has(preset.id)) merged.set(preset.id, preset);
  }
  return [...merged.values()].slice(0, 100);
}

export function savePresets(storage: Pick<Storage, "setItem">, presets: InitialPosePreset[]) {
  for (const preset of presets) validatePositionPreset(preset, Infinity);
  storage.setItem(PRESET_KEY, JSON.stringify(presets));
}

export function presetMatches(
  preset: InitialPosePreset,
  ids: string[],
): boolean {
  return (
    preset.positions.length === ids.length &&
    ids.every((id) => preset.positions.some((p) => p.vehicleId === id))
  );
}


const POSITION_ADDRESS_KEY = "swarm-lab-position-addresses:v1";

export function validPositionAddress(address: string): boolean {
  const parts = address.split(".");
  return parts.length === 4 &&
    parts.every((part) => /^(0|[1-9]\d{0,2})$/.test(part) && Number(part) <= 255) &&
    Number(parts[0]) !== 0 && Number(parts[0]) !== 127 && Number(parts[0]) < 224;
}

export const positionVehicleModels = [
  { id: "m5stack", label: "M5stack" },
  { id: "huaner", label: "幻儿" },
  { id: "tello", label: "TELLO" },
] as const;

type PositionVehicleModel = (typeof positionVehicleModels)[number]["id"];
type M5stackProfile = { model: "m5stack"; settings: { address?: string } };

export type PositionVehicleProfile = M5stackProfile | {
  model: Exclude<PositionVehicleModel, "m5stack">;
  settings: Record<string, never>;
};

export function positionVehicleAddress(id: string, profile: M5stackProfile): string {
  return profile.settings.address ?? automaticVehicleAddress(id.split("/").pop() ?? "") ?? "";
}

const POSITION_VEHICLE_KEY = "swarm-lab-position-vehicles:v1";

export function loadPositionVehicles(storage: Pick<Storage, "getItem">): Map<string, PositionVehicleProfile> {
  const parse = (key: string): unknown => {
    try {
      return JSON.parse(storage.getItem(key) ?? "null");
    } catch {
      return null;
    }
  };
  const profiles = new Map<string, PositionVehicleProfile>();
  const saved = parse(POSITION_VEHICLE_KEY);
  if (object(saved)) {
    for (const [id, profile] of Object.entries(saved)) {
      if (object(profile) && profile.model === "m5stack" && object(profile.settings) &&
          (profile.settings.address === undefined || typeof profile.settings.address === "string")) {
        profiles.set(id, { model: "m5stack", settings: { address: profile.settings.address } });
      } else if (object(profile) && (profile.model === "huaner" || profile.model === "tello")) {
        profiles.set(id, { model: profile.model, settings: {} });
      }
    }
    return profiles;
  }
  const oldAddresses = parse(POSITION_ADDRESS_KEY);
  if (object(oldAddresses)) {
    for (const [id, address] of Object.entries(oldAddresses)) {
      if (typeof address === "string" && validPositionAddress(address)) {
        profiles.set(id, { model: "m5stack", settings: { address } });
      }
    }
  }
  return profiles;
}

export function savePositionVehicles(storage: Pick<Storage, "setItem">, profiles: Map<string, PositionVehicleProfile>) {
  storage.setItem(POSITION_VEHICLE_KEY, JSON.stringify(Object.fromEntries(profiles)));
}
