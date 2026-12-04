import type { RealConfig } from "./deviceSession";

export type VehicleIpMode = "auto" | "custom";

/** Standard car addresses reserve hosts 81–254 for car1–car174. */
export function automaticVehicleAddress(id: string): string | null {
  const match = /^car(\d+)$/i.exec(id);
  const number = match ? Number(match[1]) : 0;
  return Number.isInteger(number) && number >= 1 && number <= 174
    ? `10.1.1.${80 + number}`
    : null;
}

export function inferVehicleIpModes(config: RealConfig): VehicleIpMode[] {
  return config.vehicles.map((vehicle) =>
    automaticVehicleAddress(vehicle.vehicle_id) === vehicle.address ? "auto" : "custom",
  );
}

/** Custom addresses remain attached to their slots across identifier changes. */
export function applyVehicleIpModes(config: RealConfig, modes: VehicleIpMode[]): RealConfig {
  const next = structuredClone(config);
  next.vehicles.forEach((vehicle, index) => {
    const address = automaticVehicleAddress(vehicle.vehicle_id);
    if (modes[index] === "auto" && address) vehicle.address = address;
  });
  return next;
}

export function validateVehicleIds(ids: string[], count: number): void {
  if (ids.length !== count) throw new Error("车辆映射必须保留原配置的车辆数量和槽位顺序");
  if (ids.some((id) => id.trim() !== id || !/^[A-Za-z_][A-Za-z0-9_]*$/.test(id)))
    throw new Error("车辆编号须以字母或下划线开头，仅包含字母、数字和下划线，例如 car3");
  if (new Set(ids).size !== ids.length) throw new Error("车辆编号不能重复");
}

/** Rewrite named references in topology and task data, leaving function names intact. */
function remapReferences(value: unknown, mapping: Map<string, string>): unknown {
  if (Array.isArray(value)) return value.map((item) => remapReferences(item, mapping));
  if (value === null || typeof value !== "object") return value;
  return Object.fromEntries(Object.entries(value).map(([key, item]) => {
    if (["node_id", "source_id", "target_id"].includes(key) && typeof item === "string")
      return [key, mapping.get(item) ?? item];
    if (key === "active_edges" && Array.isArray(item))
      return [key, item.map((pair: string[]) => pair.map((id) => mapping.get(id) ?? id))];
    return [key, remapReferences(item, mapping)];
  }));
}

/** Vehicle slots retain their role, address, matrices, and reference functions. */
export function remapVehicleIds(config: RealConfig, ids: string[]): RealConfig {
  validateVehicleIds(ids, config.vehicles.length);
  const mapping = new Map(config.vehicles.map((vehicle, i) => [vehicle.vehicle_id, ids[i]]));
  const next = structuredClone(config);
  next.vehicles.forEach((vehicle, i) => { vehicle.vehicle_id = ids[i]; });
  next.leader_target_velocities = Object.fromEntries(
    Object.entries(next.leader_target_velocities).map(([id, reference]) => [mapping.get(id) ?? id, reference]),
  );
  next.topology = remapReferences(next.topology, mapping) as RealConfig["topology"];
  if (next.subspace_control.task_feedback)
    next.subspace_control.task_feedback = remapReferences(next.subspace_control.task_feedback, mapping) as RealConfig["subspace_control"]["task_feedback"];
  return next;
}
