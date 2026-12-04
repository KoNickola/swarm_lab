import type { RealConfig } from "./deviceSession";

export function hasBearingRoles(config: RealConfig): boolean {
  const mask = config.topology.leader_mask;
  return (
    (config.algorithm === "bearing" || config.algorithm === "bearing_projection") &&
    Array.isArray(mask) &&
    mask.length === config.vehicles.length &&
    mask.every((value) => typeof value === "boolean")
  );
}

/** Keep effective roles and display labels aligned without discarding saved references. */
export function changeBearingRole(
  config: RealConfig,
  vehicleId: string,
  role: "leader" | "follower",
): RealConfig {
  if (!hasBearingRoles(config)) throw new Error("当前配置没有有效的 Bearing 角色掩码");
  const index = config.vehicles.findIndex((vehicle) => vehicle.vehicle_id === vehicleId);
  if (index < 0) throw new Error("车辆不在当前配置中");
  const next = structuredClone(config);
  next.topology.leader_mask![index] = role === "leader";
  next.vehicles.forEach((vehicle, i) => {
    vehicle.role = next.topology.leader_mask![i] ? "leader" : "follower";
  });
  // Inactive references remain available when a vehicle is promoted again.
  if (role === "leader" && !(vehicleId in next.leader_target_velocities)) {
    next.leader_target_velocities[vehicleId] = [0, 0, 0];
  }
  return next;
}
