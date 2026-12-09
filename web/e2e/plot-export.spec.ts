import { expect, test } from "@playwright/test";

test("科研绘图使用当前回放时刻和选中的智能体", async ({ page }) => {
  const record = {
    run_id: "plot-example",
    file_name: "poses.csv",
    sample_hz: 5,
    status: "completed",
    created_at: "2026-07-31T12:00:00Z",
  };
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: [record] } }));
  await page.route("**/api/recordings/plot-example", (route) => route.fulfill({
    json: { metadata: record, samples: [
      [0, "car_a", "world", 0, 0, 0, 0],
      [1, "car_a", "world", 1, 1, 0, 0],
      [1, "car_b", "world", 2, 1, 0, 0],
    ] },
  }));
  await page.route("**/api/plot?**", (route) => route.fulfill({
    contentType: "image/svg+xml",
    body: '<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10"><circle cx="5" cy="5" r="3"/></svg>',
  }));
  await page.goto("/");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  await page.getByText("web_mocap", { exact: true }).click();
  await page.getByRole("button", { name: /poses.csv/ }).click();
  await page.getByRole("slider", { name: "回放进度" }).fill("1");
  const panel = page.getByRole("region", { name: "绘图", exact: true });
  await panel.getByRole("combobox", { name: "图表类型", exact: true }).selectOption("state");
  await panel.getByRole("combobox", { name: "图表格式", exact: true }).selectOption("svg");
  await panel.getByRole("button", { name: "填入当前回放时刻" }).click();
  await panel.getByText("绘图细节", { exact: true }).click();
  const gap = panel.getByRole("spinbutton", { name: "允许的采样时间差（秒）" });
  await expect(gap).toHaveAttribute("placeholder", "默认 0.6 秒");
  await expect(gap).toHaveAccessibleDescription(/标为缺测/);
  await panel.getByRole("checkbox", { name: "car_b" }).uncheck();
  const request = page.waitForRequest((item) => new URL(item.url()).pathname === "/api/plot");
  await panel.getByRole("button", { name: "生成图表" }).click();
  const query = new URL((await request).url()).searchParams;
  expect(query.get("at_s")).toBe("1.000000");
  expect(query.getAll("agent")).toEqual(["car_a"]);
  expect(query.get("kind")).toBe("state");
  await expect(panel.getByRole("link", { name: "下载 SVG" })).toHaveAttribute("download", "state.svg");
  await expect(panel.getByRole("img", { name: "图表预览" })).toBeVisible();
  await page.route("**/api/plot?**", (route) => route.fulfill({ status: 404, json: { error: "接口不存在" } }));
  await panel.getByRole("button", { name: "生成图表" }).click();
  await expect(panel.getByRole("alert")).toContainText("请重启 Swarm Lab");
});

test("历史误差图可选择静态格式或 GIF", async ({ page }) => {
  const run = {
    run_id: "error-plots",
    status: "legacy",
    recording_name: "error_demo",
    created_at: "2026-07-31T12:00:00Z",
    sample_hz: 5,
    analysis_plots: ["bearing", "subspace_rms", "subspace_edges"],
  };
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: [run] } }));
  await page.route("**/api/recordings/error-plots", (route) => route.fulfill({
    json: { metadata: run, samples: [[0, "car_a", "", 0, 0, 0, 0]] },
  }));
  await page.route("**/api/plot?**", (route) => route.fulfill({
    contentType: "image/gif",
    body: Buffer.from("R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7", "base64"),
  }));
  await page.goto("/");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  await page.locator("summary").filter({ hasText: "error_demo" }).click();
  await page.getByRole("button", { name: /历史轨迹/ }).click();
  const panel = page.getByRole("region", { name: "绘图", exact: true });
  const kind = panel.getByRole("combobox", { name: "图表类型" });
  const format = panel.getByRole("combobox", { name: "图表格式" });

  await kind.selectOption("bearing");
  await expect(panel.getByRole("textbox", { name: "误差图 X 轴名称" })).toBeVisible();
  for (const value of run.analysis_plots) {
    await kind.selectOption(value);
    await expect(format.getByRole("option", { name: "PNG" })).toHaveCount(1);
    await format.selectOption("gif");
    await expect(panel.getByRole("spinbutton", { name: "播放速度（倍）" })).toBeVisible();
  }
  await panel.getByText("绘图细节", { exact: true }).click();
  const legend = panel.getByRole("combobox", { name: "图例", exact: true });
  await expect(legend).toHaveValue("1");
  await legend.selectOption("0");
  await panel.getByRole("textbox", { name: "图表标题" }).fill("Edge errors");
  await panel.getByRole("textbox", { name: "X 轴名称", exact: true }).fill("Elapsed seconds");
  await panel.getByRole("spinbutton", { name: "起始时间（秒）" }).fill("1");
  await panel.getByRole("combobox", { name: "网格线" }).selectOption("0");
  const request = page.waitForRequest((item) => new URL(item.url()).pathname === "/api/plot");
  await panel.getByRole("button", { name: "生成图表" }).click();
  const query = new URL((await request).url()).searchParams;
  expect(query.get("kind")).toBe("subspace_edges");
  expect(query.get("legend")).toBe("0");
  expect(query.get("title")).toBe("Edge errors");
  expect(query.get("xlabel")).toBe("Elapsed seconds");
  expect(query.get("start_s")).toBe("1");
  expect(query.get("grid")).toBe("0");
  expect(query.get("format")).toBe("gif");
  await expect(panel.getByRole("link", { name: "下载 GIF" })).toBeVisible();
});
