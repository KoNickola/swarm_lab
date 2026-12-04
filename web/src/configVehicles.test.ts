import { describe, expect, it } from "vitest";
import type { RealConfig } from "./deviceSession";
import { remapVehicleIds, validateVehicleIds } from "./configVehicles";

function fixture(): RealConfig {
  return {
    vehicles: ["car3", "car6", "car7"].map((vehicle_id) => ({
      vehicle_id, role: "peer", address: "10.1.1.83", platform: "ground_vehicle",
    })),
    leader_target_velocities: { car3: { function: { $callable: "configs.car3_reference" } } },
    topology: {
      leader_mask: [true, false, false],
      adjacency_matrix: [[0, 1, 0], [1, 0, 1], [0, 1, 0]],
      edges: [{ source_id: "car3", target_id: "car6", matrix: [[1, 0], [0, 1]] }],
      stages: [{ start_s: 2, active_edges: [["car6", "car7"]], edge_overrides: [
        { source_id: "car6", target_id: "car7", matrix: [[2, 0], [0, 2]] },
      ] }],
    },
    subspace_control: { k: 1, task_feedback: { program: { children: [
      { id: "anchor", node_id: "car3", target: [1, 0] },
      { id: "spacing", source_id: "car6", target_id: "car7", target: 1 },
    ] } } },
  } as unknown as RealConfig;
}

describe("真实车辆编号映射", () => {
  it("原子交换编号，保留原槽位的角色、地址、矩阵和函数引用", () => {
    const base = fixture();
    const next = remapVehicleIds(base, ["car6", "car3", "car9"]);
    expect(next.vehicles.map((v) => v.vehicle_id)).toEqual(["car6", "car3", "car9"]);
    expect(next.vehicles[0].address).toBe(base.vehicles[0].address);
    expect(next.topology.leader_mask).toEqual(base.topology.leader_mask);
    expect(next.topology.adjacency_matrix).toEqual(base.topology.adjacency_matrix);
    expect(next.leader_target_velocities.car6).toEqual(base.leader_target_velocities.car3);
    expect(next.leader_target_velocities.car3).toBeUndefined();
    expect(base).toEqual(fixture());
  });

  it("同步候选边、阶段边、矩阵覆盖和任务目标中的车辆引用", () => {
    const next = remapVehicleIds(fixture(), ["car6", "car3", "car9"]);
    expect(next.topology.edges).toEqual([
      { source_id: "car6", target_id: "car3", matrix: [[1, 0], [0, 1]] },
    ]);
    expect(next.topology.stages?.[0].active_edges).toEqual([["car3", "car9"]]);
    expect(next.topology.stages?.[0].edge_overrides).toEqual([
      { source_id: "car3", target_id: "car9", matrix: [[2, 0], [0, 2]] },
    ]);
    expect(next.subspace_control.task_feedback).toEqual({ program: { children: [
      { id: "anchor", node_id: "car6", target: [1, 0] },
      { id: "spacing", source_id: "car3", target_id: "car9", target: 1 },
    ] } });
  });

  it("拒绝重复、空值、话题路径、空白和车辆数量变化", () => {
    for (const ids of [["car6", "car6", "car7"], ["", "car6", "car7"],
      ["car/9", "car6", "car7"], ["9", "car6", "car7"],
      ["car9\n", "car6", "car7"], ["car9", "car6"]])
      expect(() => validateVehicleIds(ids, 3)).toThrow();
  });
});
