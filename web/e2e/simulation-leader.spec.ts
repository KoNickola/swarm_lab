import { expect, test } from "@playwright/test";
import { ARENA_VIEW_MARGIN } from "../src/coordinates";
import type { DeviceStatus } from "../src/deviceSession";

// These scenarios exercise the chassis model regardless of the startup mode.
test.beforeEach(async ({ page }) => {
  await page.goto("/");
  const platform = page.getByRole("button", { name: "平台仿真", exact: true });
  await platform.click();
  await expect(platform).toHaveAttribute("aria-pressed", "true");
});

for (const renderer of ["WebGL", "SVG"]) {
  test(`Subspace 仿真可用 ${renderer} 地图拖动领航并切换为速度函数`, async ({ page, request }) => {
    const { token } = await (await request.get("/api/session")).json();
    const response = await request.post("/api/configure", {
      headers: { "X-Swarm-Token": token, "X-Swarm-Client": "leader-fixture", "X-Swarm-Mode": "simulation" },
      data: { module: "subspace_two_y", config: { runtime: { telemetry: { live_plot_enabled: false } } } },
    });
    expect(response.ok()).toBe(true);
    const initial: DeviceStatus = await response.json();
    const [leader] = initial.bodies;
    const limits = initial.arenaLimits!;
    const getState = async (): Promise<DeviceStatus> => (await request.get("/api/state")).json();

    if (renderer === "SVG") await page.addInitScript(() => {
      const getContext = HTMLCanvasElement.prototype.getContext;
      HTMLCanvasElement.prototype.getContext = function (type: string, ...args: unknown[]) {
        return type.startsWith("webgl") ? null : Reflect.apply(getContext, this, [type, ...args]);
      } as typeof getContext;
    });
    await page.goto("/");
    const enable = page.getByLabel("启用领航跟随", { exact: true });
    await enable.click();
    await expect(enable).toBeChecked();
    await expect(page.getByRole("button", { name: "鼠标拖动领航", exact: true })).toHaveCount(0);
    const scene = page.getByTestId("map-canvas").locator(renderer === "SVG" ? "svg.fallback-map" : "canvas");
    await scene.scrollIntoViewIfNeeded();
    const bounds = (await scene.boundingBox())!;
    const pixelsPerMetre = Math.min(bounds.width / limits.x, bounds.height / limits.y) / (2 * ARENA_VIEW_MARGIN);
    const x = bounds.x + bounds.width / 2 + leader.x * pixelsPerMetre;
    const y = bounds.y + bounds.height / 2 - leader.y * pixelsPerMetre;
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 20, y - 30, { steps: 5 });
    await page.mouse.up();
    await expect.poll(async () => (await getState()).bodies[0].y).toBeCloseTo(leader.y + 30 / pixelsPerMetre, 2);
    await expect.poll(async () => (await getState()).simulationLeaders).toEqual({ [leader.id]: null });

    await page.getByText(`${leader.id} · 领航速度函数 · 当前为拖动领航`, { exact: true }).click();
    await page.getByLabel("X 速度 固定系数", { exact: true }).fill("0.08");
    await page.getByRole("button", { name: "应用速度函数并设为领航", exact: true }).click();
    await expect.poll(async () => (await getState()).simulationLeaders).toEqual({ [leader.id]: [0.08, 0] });
    await page.getByTestId("start-experiment").click();
    try {
      await expect.poll(async () => (await getState()).bodies[0].vx).toBe(0.08);
    } finally {
      await page.getByRole("button", { name: "停止", exact: true }).click();
    }
    await expect.poll(async () => (await getState()).bodies[0].vx).toBe(0);
  });
}

test("领航拖动在失焦和定时停车时释放鼠标捕获", async ({ page, request }) => {
  const { token } = await (await request.get("/api/session")).json();
  const response = await request.post("/api/configure", {
    headers: { "X-Swarm-Token": token, "X-Swarm-Client": "drag-release", "X-Swarm-Mode": "simulation" },
    data: { module: "subspace_two_y", config: { runtime: { duration_s: 3, telemetry: { live_plot_enabled: false } } } },
  });
  expect(response.ok()).toBe(true);
  const initial: DeviceStatus = await response.json();
  const leader = initial.bodies[0];
  await page.goto("/");
  const enable = page.getByLabel("启用领航跟随", { exact: true });
  await enable.click();
  await expect(enable).toBeChecked();
  const canvas = page.getByTestId("map-canvas").locator("canvas");
  const captured = () => canvas.evaluate((element) => element.hasPointerCapture(1));
  const holdLeader = async () => {
    await canvas.scrollIntoViewIfNeeded();
    const bounds = (await canvas.boundingBox())!;
    const limits = initial.arenaLimits!;
    const scale = Math.min(bounds.width / limits.x, bounds.height / limits.y) / (2 * ARENA_VIEW_MARGIN);
    await page.mouse.move(bounds.x + bounds.width / 2 + leader.x * scale,
      bounds.y + bounds.height / 2 - leader.y * scale);
    await page.mouse.down();
    await expect.poll(captured).toBe(true);
  };
  try {
    await holdLeader();
    await page.evaluate(() => window.dispatchEvent(new Event("blur")));
    await expect(enable).toBeChecked();
    await expect.poll(captured).toBe(false);
    await page.mouse.up();
    await page.getByTestId("start-experiment").click();
    await expect(page.getByText("工作台运行中", { exact: true })).toBeVisible();
    await holdLeader();
    await expect(page.getByText("实验达到配置时长，已停车", { exact: true }).first()).toBeVisible();
    await expect(enable).toBeChecked();
    await expect.poll(captured).toBe(false);
  } finally {
    await page.mouse.up();
  }
});
