export type Algorithm = "bearing" | "bearing_projection" | "subspace";
export type ExperimentMode = "simulation" | "numerical" | "real";
export type Mode =
  "idle" | "running" | "moving" | "resetting" | "estop" | "fault";
export interface Point {
  x: number;
  y: number;
}
export interface RigidBody extends Point {
  id: string;
  role: "leader" | "follower" | "peer";
  color: string;
  z: number;
  yaw: number;
  vx: number;
  vy: number;
  online: boolean;
  trail: Point[];
}
export interface InitialPosePreset {
  id: string;
  name: string;
  frame: string;
  positions: { vehicleId: string; x: number; y: number; yaw: number }[];
}
export interface UiEvent {
  id: number;
  time: number;
  level: "info" | "success" | "warning";
  message: string;
}
export interface MotionTarget extends Point {
  vehicleId: string;
}
export interface MotionJob {
  targets: MotionTarget[];
  index: number;
  from: Point;
  progress: number;
}
export interface Layers {
  axes: boolean;
  trails: boolean;
  topology: boolean;
  obstacles: boolean;
  labels: boolean;
}
