import { ARENA } from "./templates";
import type { Point } from "./types";

/** Convert viewport pixels to Three.js normalized device coordinates. */
export function screenToNdc(
  x: number,
  y: number,
  rect: { left: number; top: number; width: number; height: number },
): Point {
  if (rect.width <= 0 || rect.height <= 0) throw new Error("地图尺寸无效");
  return {
    x: ((x - rect.left) / rect.width) * 2 - 1,
    y: -((y - rect.top) / rect.height) * 2 + 1,
  };
}
export function inArena(point: Point, limit = ARENA.max): boolean {
  return (
    Number.isFinite(point.x) &&
    Number.isFinite(point.y) &&
    point.x >= -limit &&
    point.x <= limit &&
    point.y >= -limit &&
    point.y <= limit
  );
}
export function toFallbackWorld(
  x: number,
  y: number,
  rect: { left: number; top: number; width: number; height: number },
  limit = ARENA.max,
): Point {
  const ndc = screenToNdc(x, y, rect);
  return { x: ndc.x * limit * 1.25, y: ndc.y * limit * 1.25 };
}
