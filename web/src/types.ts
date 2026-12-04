export type Algorithm = "bearing" | "bearing_projection" | "subspace";
export type TemplateId = "triangle" | "rectangle" | "switching";
export type Pattern = "ring" | "star" | "chain" | "complete";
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
export interface Stage {
  name: string;
  startS: number;
  pattern: Pattern;
}
export interface ExperimentDraft {
  name: string;
  template: TemplateId;
  algorithm: Algorithm;
  controlHz: number;
  speedLimit: number;
  spacing: number;
  gain: number;
  freeX: number;
  freeY: number;
  biasX: number;
  biasY: number;
  switching: boolean;
  repeatPeriod: number | null;
  stages: Stage[];
  vehicles: { id: string; address: string; role: RigidBody["role"] }[];
}
export interface InitialPosePreset {
  id: string;
  name: string;
  frame: "world";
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
export interface SimulationState {
  config: ExperimentDraft;
  bodies: RigidBody[];
  mode: Mode;
  elapsed: number;
  clock: number;
  origins: Point[];
  motion: MotionJob | null;
  events: UiEvent[];
  nextEventId: number;
}
export interface LocalBundle {
  version: 1;
  draft: ExperimentDraft;
  presets: InitialPosePreset[];
  selectedPresetId: string;
}
export interface Layers {
  trails: boolean;
  topology: boolean;
  obstacles: boolean;
  labels: boolean;
}
