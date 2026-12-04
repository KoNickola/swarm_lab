import { expect, test } from "@playwright/test";

test("桌面地图、模拟运行、停止及急停锁定", async ({ page }) => {
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.goto("/");
  await expect(page.getByRole("heading", { name: "实验工作台" })).toBeVisible();
  await expect(page.getByText("未连接设备", { exact: true })).toBeVisible();
  await expect(
    page.getByRole("button", { name: "地图选择 car3", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "3D", exact: true }).click();
  await expect(page.getByText("SPATIAL XYZ")).toBeVisible();
  await page.getByRole("button", { name: "放大地图", exact: true }).click();
  await page.getByRole("button", { name: "重置地图视角", exact: true }).click();
  await page.getByRole("button", { name: "2D", exact: true }).click();
  await page.getByTestId("start-demo").click();
  await expect(page.getByText("演示运行中", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "停止", exact: true }).click();
  await expect(page.getByText("待机就绪", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "急停", exact: true }).click();
  await expect(page.getByTestId("start-demo")).toBeDisabled();
  await page.keyboard.press("Escape");
  await expect(
    page.getByRole("button", { name: "解除急停", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "解除急停", exact: true }).click();
  await expect(page.getByTestId("start-demo")).toBeEnabled();
  await page.screenshot({
    path: "test-results/desktop-console.png",
    fullPage: true,
  });
  expect(errors).toEqual([]);
});

test("配置保存重载、模板切换与拓扑编辑", async ({ page }) => {
  await page.goto("/");
  await page.getByLabel("方案名称", { exact: true }).fill("浏览器保存测试");
  await page.getByLabel("速度上限", { exact: true }).fill("0.2");
  await page.getByRole("button", { name: "应用演示配置", exact: true }).click();
  await page.getByRole("button", { name: "保存草稿", exact: true }).click();
  await page.reload();
  await expect(page.getByLabel("方案名称", { exact: true })).toHaveValue(
    "浏览器保存测试",
  );
  await expect(page.getByLabel("速度上限", { exact: true })).toHaveValue("0.2");
  await page.getByLabel("实验模板", { exact: true }).selectOption("switching");
  await expect(page.locator(".body-card")).toHaveCount(6);
  await page.getByRole("button", { name: "子空间与拓扑", exact: true }).click();
  await page.getByLabel("阶段 2 开始时间", { exact: true }).fill("3");
  await page.getByRole("button", { name: "应用演示配置", exact: true }).click();
  await expect(page.getByRole("alert")).toHaveCount(0);
});

test("点选移动、取消与逐车复位完成", async ({ page }) => {
  await page.goto("/");
  await page.getByRole("button", { name: "选择目标", exact: true }).click();
  const bounds = await page.getByTestId("map-canvas").boundingBox();
  if (!bounds) throw new Error("地图无尺寸");
  await page
    .getByTestId("map-canvas")
    .click({ position: { x: bounds.width / 2, y: bounds.height / 2 } });
  await expect(
    page.getByRole("button", { name: "执行演示", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "执行演示", exact: true }).click();
  await expect(page.getByText("点选移动中", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "停止", exact: true }).click();
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page
    .getByRole("button", { name: "采集当前模拟位置", exact: true })
    .click();
  await page
    .getByLabel("初始位置方案名称", { exact: true })
    .fill("复位演示测试");
  await page.getByRole("button", { name: "保存方案", exact: true }).click();
  await page.getByRole("button", { name: "一键复位演示", exact: true }).click();
  await expect(
    page.getByText("全部车辆复位演示完成", { exact: true }),
  ).toBeVisible({ timeout: 15000 });
  await expect(page.getByText("待机就绪", { exact: true })).toBeVisible();
});

test("JSON 导入校验、导出与恢复", async ({ page }) => {
  await page.goto("/");
  const exported = page.waitForEvent("download");
  await page.getByRole("button", { name: "导出 JSON", exact: true }).click();
  expect((await exported).suggestedFilename()).toBe("swarm-lab-ui.json");
  await page.getByLabel("导入配置文件").setInputFiles({
    name: "invalid.json",
    mimeType: "application/json",
    buffer: Buffer.from('{"version":2}'),
  });
  await expect(page.getByRole("alert")).toContainText("导入失败");
  await expect(page.locator(".body-card")).toHaveCount(3);
  const raw = await page.evaluate(() =>
    localStorage.getItem("swarm-lab-ui:v1"),
  );
  // Export does not implicitly persist a draft.
  expect(raw).toBeNull();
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
  await expect(
    page.getByRole("button", { name: "一键复位演示", exact: true }),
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

test("合法 JSON 导入恢复配置和车辆组", async ({ page }) => {
  await page.goto("/");
  await page.getByLabel("实验模板", { exact: true }).selectOption("rectangle");
  await page.getByLabel("方案名称", { exact: true }).fill("四车配置备份");
  await page.getByRole("button", { name: "保存草稿", exact: true }).click();
  const raw = await page.evaluate(() =>
    localStorage.getItem("swarm-lab-ui:v1"),
  );
  if (!raw) throw new Error("配置未保存");
  await page.getByLabel("实验模板", { exact: true }).selectOption("triangle");
  await page.getByLabel("导入配置文件").setInputFiles({
    name: "valid.json",
    mimeType: "application/json",
    buffer: Buffer.from(raw),
  });
  await expect(page.locator(".body-card")).toHaveCount(4);
  await expect(page.getByLabel("方案名称", { exact: true })).toHaveValue(
    "四车配置备份",
  );
  await expect(page.getByRole("alert")).toHaveCount(0);
});

test("无效初始位置保持可编辑并阻止复位", async ({ page }) => {
  await page.goto("/");
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  const x = page.getByLabel("car3 初始 X", { exact: true });
  await x.fill("3");
  await expect(x).toHaveValue("3");
  await page.getByRole("button", { name: "一键复位演示", exact: true }).click();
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
    if (url.pathname.startsWith("/api/")) external.push(request.url());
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
