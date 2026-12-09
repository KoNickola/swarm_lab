import { execFileSync } from "node:child_process";
import { expect, test } from "@playwright/test";

test("拓扑状态应用配置几何，并保留连接示意作为后备", async ({ page }) => {
  const state = JSON.parse(execFileSync("python3", ["-c", `
import json
from swarm.web_bridge.runtime import DeviceRuntime
runtime = DeviceRuntime('bearing_three')
try:
    print(json.dumps(runtime.status()))
finally:
    runtime.close()
`], { cwd: "..", encoding: "utf8" }));
  await page.route("**/api/**", async (route) => {
    const path = new URL(route.request().url()).pathname;
    const json = path === "/api/session" ? { token: "preview" }
      : path === "/api/catalog" ? { configs: [] } : state;
    await route.fulfill({ json });
  });
  await page.goto("/");
  await page.getByRole("button", { name: "真实实验", exact: true }).click();
  await expect(page.getByRole("img", { name: "期望构型参考图（世界 XY）" })).toHaveCount(0);
  await page.getByRole("button", { name: "地图图层", exact: true }).click();
  const axes = page.getByRole("checkbox", { name: "坐标轴", exact: true });
  await axes.uncheck();
  await expect(page.getByRole("group", { name: "地图坐标轴" })).toHaveCount(0);
  await axes.check();
  await expect(page.getByRole("group", { name: "地图坐标轴" })).toBeVisible();
  await page.getByRole("checkbox", { name: "实验拓扑与期望构型", exact: true }).check();
  await page.getByRole("button", { name: "地图图层", exact: true }).click();
  const plot = page.getByRole("img", { name: "期望构型参考图（世界 XY）" });
  await expect(plot).toBeVisible();
  await expect(plot.locator("line")).toHaveCount(3);
  await expect(plot.locator("text")).toHaveText(["car3", "car6", "car7"]);
  const dots = await plot.locator("circle").evaluateAll((nodes) => nodes.map((node) =>
    [Number(node.getAttribute("cx")), Number(node.getAttribute("cy"))]));
  expect(dots[1][0]).toBeGreaterThan(dots[0][0]);
  expect(dots[1][1]).toBeCloseTo(dots[0][1]);
  expect(dots[2][0]).toBeCloseTo(dots[0][0]);
  expect(dots[2][1]).toBeLessThan(dots[0][1]);
  await page.setViewportSize({ width: 320, height: 900 });
  await plot.scrollIntoViewIfNeeded();
  const bounds = await plot.boundingBox();
  expect(bounds!.x).toBeGreaterThanOrEqual(0);
  expect(bounds!.x + bounds!.width).toBeLessThanOrEqual(320);
  state.formationPreview = null;
  await expect(page.getByRole("img", { name: "当前拓扑连接示意图" })).toBeVisible();
  await expect(page.getByText("该配置仅显示连接关系", { exact: true })).toBeVisible();
  delete state.formationPreview;
  await expect(plot).toBeVisible();
  await expect(plot.locator("text")).toHaveText(["car3", "car6", "car7"]);
});
