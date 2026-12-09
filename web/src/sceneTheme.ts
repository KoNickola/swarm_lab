export const COLORS = [
  "#71dfbc",
  "#86aaff",
  "#e8b975",
  "#cf9bf5",
  "#f184a1",
  "#78d3e4",
];

const tokenNames = {
  background: "--color-map",
  floor: "--color-map-floor",
  grid: "--color-map-grid",
  gridMajor: "--color-map-grid-major",
  boundary: "--color-map-boundary",
  axisX: "--color-map-axis-x",
  axisY: "--color-map-axis-y",
  axisZ: "--color-map-axis-z",
  topology: "--color-map-topology",
  obstacle: "--color-map-obstacle",
  obstacleEdge: "--color-map-obstacle-edge",
  preset: "--color-map-preset",
  target: "--color-warning",
  wheel: "--color-map-wheel",
  sensor: "--color-map-sensor",
  sky: "--color-light-sky",
  groundLight: "--color-light-ground",
} as const;
export type SceneTheme = Record<keyof typeof tokenNames, string>;

/** Canvas converts CSS OKLCH tokens to sRGB values accepted by Three.js. */
export function readSceneTheme(): SceneTheme {
  const style = getComputedStyle(document.documentElement);
  const context = document
    .createElement("canvas")
    .getContext("2d", { willReadFrequently: true });
  if (!context) throw new Error("Canvas colour conversion unavailable");
  return Object.fromEntries(
    Object.entries(tokenNames).map(([key, token]) => {
      const value = style.getPropertyValue(token).trim();
      if (!value) throw new Error(`Missing scene token: ${token}`);
      context.clearRect(0, 0, 1, 1);
      context.fillStyle = value;
      context.fillRect(0, 0, 1, 1);
      const rgb = context.getImageData(0, 0, 1, 1).data;
      return [
        key,
        `#${Array.from(rgb.slice(0, 3))
          .map((v) => v.toString(16).padStart(2, "0"))
          .join("")}`,
      ];
    }),
  ) as SceneTheme;
}
