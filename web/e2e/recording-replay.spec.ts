import { expect, test } from "@playwright/test";

test("动捕记录可从数据分析打开、播放和拖动", async ({ page }) => {
  const record = {
    run_id: "61cfc51560914d17a30547515667c57b",
    created_at: "2026-07-01T08:00:00Z",
    topic_prefix: "/mocap",
    duration_s: 2,
    sample_hz: 20,
    status: "completed",
  };
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: [record] } }));
  await page.route(`**/api/recordings/${record.run_id}`, (route) => route.fulfill({
    json: {
      metadata: record,
      samples: [
        [0, "first_body", "world", 0, 0, 0, 0],
        [2, "last_body", "world", 1, 1, 0, 0],
      ],
    },
  }));
  await page.goto("/");
  const dimensions = page.getByRole("group", { name: "地图维度" });
  await expect(dimensions.getByRole("button", { name: "2D", exact: true })).toHaveAttribute("aria-pressed", "true");
  const trails = page.getByRole("button", { name: "显示/隐藏轨迹" });
  await expect(trails).toHaveAttribute("aria-pressed", "true");
  await trails.click();
  await expect(trails).toHaveAttribute("aria-pressed", "false");
  await trails.click();
  await expect(trails).toHaveAttribute("aria-pressed", "true");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  const view = page.getByRole("region", { name: "空间视图" });
  const controls = view.locator(".map-stage + .map-control-strip").getByRole("group", { name: "回放控制" });
  const sidebar = page.getByRole("complementary", { name: "回放数据" });
  const bodies = page.getByRole("complementary", { name: "刚体设备" });
  await expect(view.getByTestId("map-canvas")).toBeVisible();
  const coordinateAxes = view.getByRole("group", { name: "地图坐标轴" });
  await expect(coordinateAxes.getByText("X", { exact: true })).toBeVisible();
  await expect(coordinateAxes.getByText("Y", { exact: true })).toBeVisible();
  await expect(coordinateAxes.getByText("Z", { exact: true })).toHaveCount(0);
  await dimensions.getByRole("button", { name: "3D", exact: true }).click();
  await expect(dimensions.getByRole("button", { name: "3D", exact: true })).toHaveAttribute("aria-pressed", "true");
  await expect(coordinateAxes.getByText("Z", { exact: true })).toBeVisible();
  await dimensions.getByRole("button", { name: "2D", exact: true }).click();
  await view.getByRole("button", { name: "地图图层" }).click();
  await trails.click();
  await expect(view.getByRole("checkbox", { name: "运动轨迹" })).not.toBeChecked();
  await trails.click();
  await expect(view.getByRole("checkbox", { name: "运动轨迹" })).toBeChecked();
  const axes = view.getByRole("checkbox", { name: "坐标轴" });
  await axes.uncheck();
  await expect(view.getByRole("group", { name: "地图坐标轴" })).toHaveCount(0);
  await axes.check();
  await view.getByRole("button", { name: "地图图层" }).click();
  await view.getByRole("button", { name: "放大地图" }).click();
  await view.getByRole("button", { name: "重置地图视角" }).click();
  await expect(controls.getByRole("button", { name: "播放", exact: true })).toBeDisabled();
  await sidebar.getByText("web_mocap", { exact: true }).click();
  const entry = sidebar.getByRole("button", { name: /\/mocap/ });
  await entry.click();
  await expect(entry).toHaveAttribute("aria-pressed", "true");
  await expect(page.getByRole("button", { name: "地图选择 first_body" })).toBeVisible();
  const firstReading = bodies.getByLabel("first_body 回放数据");
  await expect(firstReading).toContainText("0.000");
  await bodies.getByRole("button", { name: "选择回放刚体 first_body" }).click();
  await expect(bodies.getByRole("button", { name: "选择回放刚体 first_body" })).toHaveAttribute("aria-pressed", "true");
  await controls.getByRole("button", { name: "播放", exact: true }).click();
  await controls.getByRole("button", { name: "暂停", exact: true }).click();
  await controls.getByRole("slider", { name: "回放进度" }).fill("2");
  await expect(page.getByRole("button", { name: "地图选择 last_body" })).toBeVisible();
  await expect(page.getByRole("button", { name: "地图选择 first_body" })).toHaveCount(0);
  await expect(firstReading).toContainText("—");
  await expect(bodies.getByLabel("last_body 回放数据")).toContainText("2.000");
  await controls.getByRole("button", { name: "上一帧" }).click();
  await expect(page.getByRole("button", { name: "地图选择 first_body" })).toBeVisible();
  await expect(sidebar.getByRole("heading", { name: "回放数据" })).toBeVisible();
  await expect(view.getByTestId("map-canvas")).toBeVisible();
});

test("历史实验轨迹与新动捕记录出现在同一侧栏", async ({ page }) => {
  const legacy = {
    run_id: "legacy-example",
    recording_name: "bearing_three",
    created_at: "2026-07-24T17:09:57",
    file_name: "trajectory.csv",
    sample_hz: 5,
    status: "legacy",
  };
  const recent = {
    run_id: "recent-example",
    created_at: "2026-07-25T17:09:57Z",
    file_name: "poses.csv",
    topic_prefix: "/mocap",
    duration_s: 2,
    sample_hz: 20,
    status: "completed",
  };
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: [recent, legacy] } }));
  await page.route("**/api/recordings/legacy-example", (route) => route.fulfill({
    json: {
      metadata: { ...legacy, duration_s: 1 },
      samples: [[0, "legacy_car", "", 0, 0, 0, 0], [1, "legacy_car", "", 1, 1, 0, 0]],
    },
  }));

  await page.goto("/");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  const sidebar = page.getByRole("complementary", { name: "回放数据" });
  await sidebar.getByText("web_mocap", { exact: true }).click();
  await expect(sidebar.getByRole("button", { name: /poses.csv/ })).toBeVisible();
  await sidebar.locator("summary").filter({ hasText: "bearing_three" }).click();
  const history = sidebar.getByRole("button", { name: /bearing_three.*历史轨迹/ });
  await history.click();
  const view = page.getByRole("region", { name: "空间视图" });
  await expect(view.getByRole("button", { name: "地图选择 legacy_car" })).toBeVisible();
  await expect(view.getByText("未标注", { exact: true })).toBeVisible();
  const layout = await Promise.all([view.boundingBox(), sidebar.boundingBox(), history.boundingBox()]);
  expect(layout[1]!.x).toBeGreaterThan(layout[0]!.x);
  expect(layout[2]!.height).toBeGreaterThan(60);
  await expect(sidebar.getByRole("button", { name: /poses.csv/ })).toBeVisible();
});

test("导入录制清单和位姿 CSV 后打开回放", async ({ page }) => {
  const manifest = { schema_version: 1, sample_hz: 20, streams: [{ kind: "pose.xy", file: "poses.csv" }] };
  const record = {
    run_id: "imported", file_name: "poses.csv", sample_hz: 20, status: "completed",
    created_at: "2026-07-31T12:00:00Z",
  };
  let imported = false;
  await page.route("**/api/session", (route) => route.fulfill({ json: { token: "test-token" } }));
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: imported ? [record] : [] } }));
  await page.route("**/api/recordings/import", (route) => {
    expect(route.request().headers()["x-swarm-token"]).toBe("test-token");
    expect(route.request().postDataJSON()).toMatchObject({ manifest, file_name: "poses.csv" });
    imported = true;
    return route.fulfill({ status: 201, json: { run_id: "imported" } });
  });
  await page.route("**/api/recordings/imported", (route) => route.fulfill({
    json: { metadata: record, samples: [[0, "imported_car", "world", 0, 0, 0, 0]] },
  }));
  await page.goto("/");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  const sidebar = page.getByRole("complementary", { name: "回放数据" });
  const choose = page.waitForEvent("filechooser");
  await sidebar.getByRole("button", { name: "导入文件" }).click();
  await (await choose).setFiles([
    { name: "manifest.json", mimeType: "application/json", buffer: Buffer.from(JSON.stringify(manifest)) },
    { name: "poses.csv", mimeType: "text/csv", buffer: Buffer.from("time_s,entity_id,frame_id,x_m,y_m,z_m,yaw_rad\n0,imported_car,world,0,0,0,0\n") },
  ]);
  await expect(page.getByRole("button", { name: "地图选择 imported_car" })).toBeVisible();
  await expect(sidebar.getByRole("button", { name: /poses.csv/ })).toHaveAttribute("aria-pressed", "true");
});
