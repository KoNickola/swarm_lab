import type { Point } from "./types";

export const DEFAULT_ARENA_LIMITS = { x: 2.5, y: 2 } satisfies Point;
export const ARENA_VIEW_MARGIN = 1.25;

/** Normalize legacy square limits and per-axis half-extents in metres. */
export function arenaHalfExtents(limit: number | Point): Point {
  return typeof limit === "number" ? { x: limit, y: limit } : limit;
}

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
export function inArena(point: Point, limit: number | Point = 2): boolean {
  const { x, y } = arenaHalfExtents(limit);
  return (
    Number.isFinite(point.x) &&
    Number.isFinite(point.y) &&
    Math.abs(point.x) <= x &&
    Math.abs(point.y) <= y
  );
}
export function toFallbackWorld(
  x: number,
  y: number,
  rect: { left: number; top: number; width: number; height: number },
  limit: number | Point = 2,
): Point {
  const ndc = screenToNdc(x, y, rect);
  const { x: xLimit, y: yLimit } = arenaHalfExtents(limit);
  // Match SVG's centered viewBox scaling, including letterboxing.
  const halfHeight = ARENA_VIEW_MARGIN * Math.max(yLimit, xLimit / (rect.width / rect.height));
  return { x: ndc.x * halfHeight * rect.width / rect.height, y: ndc.y * halfHeight };
}
