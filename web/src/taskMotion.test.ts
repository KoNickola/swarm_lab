import { describe, expect, it } from "vitest";
import type { RealConfig } from "./deviceSession";
import {
  changeTask, groupedTaskModes, insertTask, moveTask, newTaskNode, removeTask,
  taskAt, taskMotionErrors, taskRows, translationTaskModes, type TaskNode,
} from "./taskMotion";

function fixture(): RealConfig {
  const config: RealConfig = {
    name: "task-test", leader_target_velocities: {}, topology: { edges: [] },
    algorithm: "subspace", control_space: "planar_xy",
    vehicles: ["car3", "car6"].map((vehicle_id) => ({
      vehicle_id, role: "peer", platform: "ground_vehicle", address: "10.1.1.83",
    })),
    runtime: { control_hz: 50, command_speed_limit_mps: 0.3, mocap_prefix: "/vrpn_client_node",
      udp_port: 12345, udp_timeout_s: 0.2, duration_s: null, telemetry: {} },
    formation_control: { k_p: 1, projection_k_p: 1 }, ground_vehicle_control: { controller_type: "projected" },
    subspace_control: { k: 1, coefficients: [], task_feedback: {
      mode_speed_limit: 0.2, mode_acceleration_limit: 0.8, regularization: 0.000001,
      program: { kind: "sequence", children: [{ kind: "delay", seconds: 1 }] },
    } },
  };
  config.subspace_control.modes = translationTaskModes(config);
  return config;
}

describe("任务运动设计草稿", () => {
  it("插入、编辑、重排和删除任务，不改变原程序", () => {
    const config = fixture();
    const base = config.subspace_control.task_feedback!.program;
    const goal = newTaskNode("node_position", config, base);
    const inserted = insertTask(base, [], goal);
    expect(inserted.path).toEqual([1]);
    const edited = changeTask(inserted.program, [1], { ...goal, target: [0.4, 0.2] });
    expect(taskAt(edited, [1])?.target).toEqual([0.4, 0.2]);
    expect(taskAt(moveTask(edited, [1], -1), [0])?.kind).toBe("node_position");
    expect(taskRows(removeTask(edited, [1]))).toHaveLength(2);
    expect(base.children).toEqual([{ kind: "delay", seconds: 1 }]);
  });

  it("新目标 ID 避开现有目标，根叶节点可自动包入串行组", () => {
    const config = fixture();
    const first = newTaskNode("edge_length", config);
    const second = newTaskNode("node_position", config, first);
    expect(first.id).not.toBe(second.id);
    const result = insertTask(first, [], second);
    expect(result.program.kind).toBe("sequence");
    expect(result.program.children).toHaveLength(2);
  });

  it("保留编排语义，拦截空组、并行驻留和零投影轴", () => {
    const config = fixture();
    expect(taskMotionErrors(config)).toEqual([]);
    config.subspace_control.task_feedback!.program = { kind: "sequence", children: [] };
    expect(taskMotionErrors(config).join()).toContain("不能为空");
    config.subspace_control.task_feedback!.program = { kind: "parallel", children: [newTaskNode("hold", config)] };
    expect(taskMotionErrors(config).join()).toContain("驻留不能");
    config.subspace_control.task_feedback!.program = { ...newTaskNode("projected_distance", config), axis: [0, 0] };
    expect(taskMotionErrors(config).join()).toContain("非零向量");
  });

  it("兼容旧矩阵表示并创建整体平移模态", () => {
    const config = fixture();
    config.subspace_control.modes = [[1, 0], [0, 1], [1, 0], [0, 1]];
    expect(groupedTaskModes(config)).toEqual(translationTaskModes(config));
    config.subspace_control.modes = [[1, 0]];
    expect(groupedTaskModes(config)).toEqual([]);
  });

  it("畸形 JSON 返回错误而不抛出渲染异常", () => {
    const config = fixture();
    for (const program of [null, { kind: "sequence", children: "invalid" }, { kind: "release", goal_ids: "bad" },
      { kind: "constructor" }, { kind: "node_position", id: 1, axes: "bad" }]) {
      config.subspace_control.task_feedback!.program = program as unknown as TaskNode;
      expect(() => taskMotionErrors(config)).not.toThrow();
      expect(taskMotionErrors(config).length).toBeGreaterThan(0);
    }
  });
});
