import { expect, test } from "@playwright/test";

// These scenarios exercise the chassis model regardless of the startup mode.
test.beforeEach(async ({ page }) => {
  await page.goto("/");
  const platform = page.getByRole("button", { name: "平台仿真", exact: true });
  await platform.click();
  await expect(platform).toHaveAttribute("aria-pressed", "true");
});

test.beforeEach(async ({ request }) => {
  const { token } = await (await request.get("/api/session")).json();
  const response = await request.post("/api/configure", {
    headers: {
      "X-Swarm-Token": token,
      "X-Swarm-Client": "console-fixture",
      "X-Swarm-Mode": "simulation",
    },
    data: {
      module: "bearing_three",
      config: { runtime: { telemetry: { record_enabled: false, live_plot_enabled: false } } },
    },
  });
  expect(response.ok()).toBe(true);
});

test("桌面地图、仿真运行、停止及急停锁定", async ({ page }) => {
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.goto("/");
  await expect(page.getByRole("heading", { name: "实验工作台" })).toBeVisible();
  await expect(page.getByRole("button", { name: "平台仿真", exact: true })).toHaveAttribute("aria-pressed", "true");
  await expect(
    page.getByRole("button", { name: "地图选择 car3", exact: true }),
  ).toBeVisible();
  await expect(page.getByText("场地 5.0 × 4.0 m", { exact: true })).toHaveCount(0);
  await page.getByRole("button", { name: "3D", exact: true }).click();
  await expect(page.getByText("SPATIAL XYZ")).toBeVisible();
  await page.getByRole("button", { name: "放大地图", exact: true }).click();
  await page.getByRole("button", { name: "重置地图视角", exact: true }).click();
  await page.getByRole("button", { name: "2D", exact: true }).click();
  await page.getByTestId("start-experiment").click();
  await expect(page.getByText("工作台运行中", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "停止", exact: true }).click();
  await expect(page.getByText("待机就绪", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "急停", exact: true }).click();
  await expect(page.getByTestId("start-experiment")).toBeDisabled();
  await page.keyboard.press("Escape");
  await expect(
    page.getByRole("button", { name: "解除急停", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "解除急停", exact: true }).click();
  await expect(page.getByTestId("start-experiment")).toBeEnabled();
  await page.screenshot({
    path: "test-results/desktop-console.png",
    fullPage: true,
  });
  expect(errors).toEqual([]);
});

test("点选移动、取消与同步复位完成", async ({ page }) => {
  await page.goto("/");
  await page.getByRole("button", { name: "选择目标", exact: true }).click();
  const bounds = await page.getByTestId("map-canvas").boundingBox();
  if (!bounds) throw new Error("地图无尺寸");
  await page
    .getByTestId("map-canvas")
    .click({ position: { x: bounds.width / 2, y: bounds.height / 2 } });
  await expect(
    page.getByRole("button", { name: "执行仿真移动", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "执行仿真移动", exact: true }).click();
  await expect(page.getByText("点选移动中", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "停止", exact: true }).click();
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page
    .getByRole("button", { name: "采集当前仿真位置", exact: true })
    .click();
  await page
    .getByLabel("初始位置方案名称", { exact: true })
    .fill("复位演示测试");
  await page.getByRole("button", { name: "保存方案", exact: true }).click();
  await page.getByRole("button", { name: "执行仿真复位", exact: true }).click();
  await expect(
    page.getByRole("alert").getByText("位置闭环任务完成，已停车", { exact: true }),
  ).toBeVisible({ timeout: 15000 });
  await expect(page.getByText("待机就绪", { exact: true })).toBeVisible();
});

test("移动端折叠面板、选择刚体与地图", async ({ page }) => {
  await page.setViewportSize({ width: 390, height: 844 });
  await page.goto("/");
  await expect(page.getByRole("heading", { name: "实验工作台" })).toBeVisible();
  await page.getByRole("button", { name: "刚体列表", exact: true }).click();
  await page.locator(".body-card").nth(1).click();
  await page.getByRole("button", { name: "收起刚体列表", exact: true }).click();
  await page.getByRole("button", { name: "配置面板", exact: true }).click();
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page.getByRole("button", { name: "采集当前仿真位置", exact: true }).click();
  await expect(
    page.getByRole("button", { name: "执行仿真复位", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "收起配置面板", exact: true }).click();
  expect(
    await page.evaluate(
      () => document.documentElement.scrollWidth <= window.innerWidth,
    ),
  ).toBe(true);
  await page.screenshot({
    path: "test-results/mobile-console.png",
    fullPage: true,
  });
});

test("无效初始位置保持可编辑并阻止复位", async ({ page }) => {
  await page.goto("/");
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page.getByRole("button", { name: "采集当前仿真位置", exact: true }).click();
  const x = page.getByLabel("car3 初始 X", { exact: true });
  await expect(x).toHaveAttribute("max", "2.5");
  await expect(page.getByLabel("car3 初始 Y", { exact: true })).toHaveAttribute("max", "2");
  await x.fill("3");
  await expect(x).toHaveValue("3");
  await page.getByRole("button", { name: "执行仿真复位", exact: true }).click();
  await expect(page.getByRole("alert")).toContainText("场地");
  await expect(page.getByText("待机就绪", { exact: true })).toBeVisible();
  await x.fill("-0.6");
  await expect(x).toHaveValue("-0.6");
});

test("本地字体与三维渲染可用，无外部接口请求", async ({ page }) => {
  const external: string[] = [];
  page.on("request", (request) => {
    const url = new URL(request.url());
    if (url.protocol.startsWith("http") && url.hostname !== "127.0.0.1")
      external.push(request.url());
  });
  await page.goto("/");
  await page.evaluate(() => document.fonts.ready);
  expect(
    await page.evaluate(() =>
      document.fonts.check('12px "Noto Sans SC"', "实验工作台"),
    ),
  ).toBe(true);
  await expect(page.locator(".three-mount canvas")).toBeVisible();
  await page.getByRole("button", { name: "3D", exact: true }).click();
  await expect(page.locator(".three-mount canvas")).toBeVisible();
  await page.screenshot({
    path: "test-results/three-dimensional-console.png",
    fullPage: true,
  });
  expect(external).toEqual([]);
});

test("切换至真实实验时保留已应用的配置和位置方案", async ({ page }) => {
  await page.goto("/");
  const module = page.getByLabel("Python 实验配置", { exact: true });
  await expect(page.getByText("已应用 bearing_three · 3 车", { exact: true })).toBeVisible();
  await module.selectOption("switch_subspace_six_line");
  await expect(page.getByText("所选配置待应用。", { exact: true })).toBeVisible();
  await expect(page.locator(".body-card strong")).toHaveText(["car3", "car6", "car7"]);
  await page.locator(".config-switch-actions")
    .getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect(page.getByText("已应用 switch_subspace_six_line · 6 车", { exact: true })).toBeVisible();
  await expect(page.locator(".body-card strong"))
    .toHaveText(["car1", "car2", "car3", "car5", "car6", "car8"]);
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page.getByRole("button", { name: "采集当前仿真位置", exact: true }).click();
  await page.getByRole("button", { name: "保存方案", exact: true }).click();
  await page.getByRole("button", { name: "真实实验", exact: true }).click();
  try {
    await expect(page.getByRole("button", { name: "连接动捕", exact: true })).toBeVisible();
    await expect(page.getByRole("button", { name: "启动真实实验", exact: true })).toBeDisabled();
    await expect(page.getByLabel("初始位置方案名称")).toBeVisible();
    await page.getByRole("tab", { name: "实验配置", exact: true }).click();
    await expect(module).toHaveValue("switch_subspace_six_line");
  } finally {
    await page.getByRole("button", { name: "平台仿真", exact: true }).click();
  }
  await expect(page.locator(".body-card")).toHaveCount(6);
});
