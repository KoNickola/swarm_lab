import { describe, expect, it } from "vitest";
import { changeBearingRole, hasBearingRoles } from "./configRoles";
import type { RealConfig } from "./deviceSession";

function fixture(algorithm: RealConfig["algorithm"] = "bearing"): RealConfig {
  return {
    name: "roles-test",
    algorithm,
    control_space: "planar_xy",
    vehicles: ["car3", "car6", "car7"].map((vehicle_id, i) => ({
      vehicle_id,
      address: `10.1.1.${83 + i}`,
      platform: "ground_vehicle",
      role: i === 0 ? "leader" : "follower",
    })),
    topology: { leader_mask: [true, false, false] },
    leader_target_velocities: { car3: [0.1, 0, 0] },
    runtime: {
      control_hz: 20,
      command_speed_limit_mps: 0.2,
      mocap_prefix: "/vrpn_client_node",
      udp_port: 1234,
      udp_timeout_s: 0.1,
      duration_s: null,
      telemetry: {},
    },
    formation_control: { k_p: 1, projection_k_p: 1 },
    ground_vehicle_control: { controller_type: "projected" },
    subspace_control: { k: 1 },
  };
}

describe("Bearing 真实角色草稿", () => {
  for (const algorithm of ["bearing", "bearing_projection"] as const) {
    it(`${algorithm} 同步角色掩码和标签，新 Leader 使用零速度参考`, () => {
      const base = fixture(algorithm);
      const next = changeBearingRole(base, "car6", "leader");
      expect(next.topology.leader_mask).toEqual([true, true, false]);
      expect(next.vehicles.map((v) => v.role)).toEqual(["leader", "leader", "follower"]);
      expect(next.leader_target_velocities.car6).toEqual([0, 0, 0]);
      expect(next.leader_target_velocities.car3).toEqual([0.1, 0, 0]);
      expect(base).toEqual(fixture(algorithm));
    });
  }

  it("改为 Follower 再改回 Leader 保留已有函数参考", () => {
    const base = fixture();
    base.leader_target_velocities.car3 = { function: { $callable: "configs.reference" } };
    const follower = changeBearingRole(base, "car3", "follower");
    expect(follower.topology.leader_mask).toEqual([false, false, false]);
    expect(follower.vehicles[0].role).toBe("follower");
    const restored = changeBearingRole(follower, "car3", "leader");
    expect(restored.leader_target_velocities).toEqual(base.leader_target_velocities);
  });

  it("其他车辆的角色标签按有效掩码同步", () => {
    const base = fixture();
    base.vehicles[1].role = "leader";
    const next = changeBearingRole(base, "car7", "leader");
    expect(next.vehicles[1].role).toBe("follower");
  });

  it("拒绝子空间配置、无效掩码和未知车辆", () => {
    expect(hasBearingRoles(fixture("subspace"))).toBe(false);
    const base = fixture();
    base.topology.leader_mask = [true];
    expect(() => changeBearingRole(base, "car3", "follower")).toThrow();
    expect(() => changeBearingRole(fixture(), "unknown", "leader")).toThrow();
  });
});
