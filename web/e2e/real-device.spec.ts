import { execFileSync } from "node:child_process";
import { expect, test, type Page } from "@playwright/test";

// Fixtures are read from the current Python modules without initializing ROS or UDP.
const configs = JSON.parse(
  execFileSync(
    "python3",
    [
      "-c",
      `
import json
from swarm.web_bridge.configuration import configure, plain
print(json.dumps({name: plain(configure(name)) for name in ['bearing_three', 'switch_subspace_six_line']}))
`,
    ],
    { cwd: "..", encoding: "utf8" },
  ),
);

async function mockDevice(page: Page) {
  const commands: { action: string; [key: string]: unknown }[] = [];
  const applied: unknown[] = [];
  const state = {
    schemaVersion: 1,
    connected: false,
    armed: false,
    mode: "idle",
    configModule: "bearing_three",
    config: structuredClone(configs.bearing_three),
    revision: 1,
    elapsed: 0,
    stage: null,
    edges: [
      ["car3", "car6"],
      ["car3", "car7"],
    ],
    events: [],
    fault: "",
    motion: null,
    leaseOwner: "",
    monitorOnly: false,
    worldFrame: "world",
    arenaLimit: 2,
    mocapTimeoutS: 0.5,
    leaseTimeoutS: 2,
    bodies: configs.bearing_three.vehicles.map(
      (vehicle: { vehicle_id: string; role: string }, i: number) => ({
        id: vehicle.vehicle_id,
        role: vehicle.role,
        x: i * 0.4,
        y: 0.2,
        z: 0.04,
        yaw: 0,
        vx: 0,
        vy: 0,
        online: false,
        tracked: false,
        frameId: "world",
        udpSent: null,
        trail: [],
      }),
    ),
  };
  await page.route("**/api/**", async (route) => {
    const url = new URL(route.request().url());
    const request = route.request();
    const body = request.method() === "POST" ? request.postDataJSON() : {};
    let value: unknown = state;
    if (url.pathname === "/api/session")
      value = { schemaVersion: 1, token: "test-session" };
    if (url.pathname === "/api/catalog")
      value = {
        configs: Object.entries(configs).map(([module, config]) => ({
          module,
          name: (config as { name: string }).name,
          vehicleIds: (
            config as { vehicles: { vehicle_id: string }[] }
          ).vehicles.map((vehicle) => vehicle.vehicle_id),
        })),
      };
    if (url.pathname === "/api/config")
      value = {
        module: url.searchParams.get("module"),
        config: configs[url.searchParams.get("module")!],
      };
    if (url.pathname === "/api/configure") {
      applied.push(body);
      state.config = body.config;
      state.configModule = body.module;
      state.revision += 1;
    }
    if (url.pathname === "/api/heartbeat") value = { ok: true };
    if (url.pathname === "/api/command") {
      commands.push(body);
      switch (body.action) {
        case "connect":
          state.connected = true;
          state.bodies.forEach((b: { online: boolean; tracked: boolean }) => {
            b.online = b.tracked = true;
          });
          break;
        case "disconnect":
          state.connected = state.armed = false;
          break;
        case "arm":
          state.armed = true;
          state.leaseOwner = request.headers()["x-swarm-client"];
          break;
        case "start":
          state.mode = "running";
          break;
        case "move":
          state.mode = "moving";
          break;
        case "reset":
          state.mode = "resetting";
          break;
        case "stop":
          state.mode = "idle";
          state.armed = false;
          break;
        case "estop":
          state.mode = "estop";
          state.armed = false;
          break;
        case "clear-estop":
          state.mode = "idle";
          break;
      }
    }
    await route.fulfill({ json: value });
  });
  return { commands, applied, state };
}

test("车辆编号自动同步 IP 和引用，重复编号阻止应用，提交通过真实 Bridge 校验", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  const first = page.getByLabel("槽位 1 车辆编号", { exact: true });
  const second = page.getByLabel("槽位 2 车辆编号", { exact: true });
  await first.fill("car6");
  const apply = page.getByRole("button", { name: "校验并应用真实配置", exact: true });
  await expect(apply).toBeDisabled();
  await expect(page.getByRole("button", { name: "保存草稿", exact: true })).toBeDisabled();
  await expect(page.getByRole("button", { name: "更新车辆映射", exact: true })).toHaveCount(0);
  await expect(page.locator("#real-mapping-help")).toContainText("车辆编号不能重复");
  expect(mock.applied).toHaveLength(0);
  await second.fill("car3");
  await page.getByLabel("槽位 3 车辆编号", { exact: true }).fill("car9");
  await expect(page.getByLabel("car6 真实角色", { exact: true })).toHaveValue("leader");
  await expect(page.getByLabel("car3 真实角色", { exact: true })).toHaveValue("follower");
  await page.getByText("完整真实配置 JSON", { exact: true }).click();
  const editor = page.getByLabel("完整真实配置 JSON", { exact: true });
  const value = JSON.parse(await editor.inputValue());
  expect(value.vehicles.map((v: { vehicle_id: string }) => v.vehicle_id)).toEqual(["car6", "car3", "car9"]);
  expect(value.vehicles.map((v: { address: string }) => v.address)).toEqual([
    "10.1.1.86", "10.1.1.83", "10.1.1.89",
  ]);
  expect(Object.keys(value.leader_target_velocities)).toEqual(["car6"]);
  expect(value.topology).toEqual(configs.bearing_three.topology);
  await page.getByRole("button", { name: "保存草稿", exact: true }).click();
  await first.fill("car10");
  await page.getByRole("button", { name: "载入草稿", exact: true }).click();
  await expect(first).toHaveValue("car6");
  await expect(apply).toBeEnabled();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(1);
  const submitted = mock.applied[0];
  const restored = JSON.parse(execFileSync("python3", ["-c", `
import json, sys
from swarm.web_bridge.configuration import configure, plain
value = json.load(sys.stdin)
print(json.dumps(plain(configure(value['module'], value['config']))))
`], { cwd: "..", input: JSON.stringify(submitted), encoding: "utf8" }));
  expect(restored.vehicles.map((v: { vehicle_id: string }) => v.vehicle_id)).toEqual(["car6", "car3", "car9"]);
  expect(mock.commands).toHaveLength(0);
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await expect(first).toBeDisabled();
  await expect(second).toBeDisabled();
  await expect(page.getByLabel("槽位 1 自定义 IP", { exact: true })).toBeDisabled();
  await expect(page.getByLabel("槽位 1 底盘 IP", { exact: true })).toBeDisabled();
});

test("子空间车辆编号替换同步候选边、阶段边和矩阵覆盖", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByLabel("Python 实验配置", { exact: true }).selectOption("switch_subspace_six_line");
  const source = configs.switch_subspace_six_line;
  const ids = source.vehicles.map((_: unknown, i: number) => `robot${i + 1}`);
  for (let i = 0; i < ids.length; i++) {
    await page.getByLabel(`槽位 ${i + 1} 自定义 IP`, { exact: true }).check();
    await page.getByLabel(`槽位 ${i + 1} 车辆编号`, { exact: true }).fill(ids[i]);
  }
  await page.getByRole("button", { name: "校验并应用真实配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  const submitted = mock.applied[0] as { config: typeof source };
  const mapping = new Map(source.vehicles.map((v: { vehicle_id: string }, i: number) => [v.vehicle_id, ids[i]]));
  const stage = submitted.config.topology.stages[1];
  expect(stage.active_edges).toEqual(source.topology.stages[1].active_edges.map(
    (pair: string[]) => pair.map((id) => mapping.get(id)),
  ));
  expect(stage.edge_overrides[0].matrix).toEqual(source.topology.stages[1].edge_overrides[0].matrix);
  const restored = JSON.parse(execFileSync("python3", ["-c", `
import json, sys
from swarm.web_bridge.configuration import configure, plain
value = json.load(sys.stdin)
print(json.dumps(plain(configure(value['module'], value['config']))))
`], { cwd: "..", input: JSON.stringify(mock.applied[0]), encoding: "utf8" }));
  expect(restored.topology).toEqual(submitted.config.topology);
  expect(mock.commands).toHaveLength(0);
});

test("自动 IP 随编号变化，自定义模式在保存、载入和应用后保留", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  const id = page.getByLabel("槽位 1 车辆编号", { exact: true });
  const mode = page.getByLabel("槽位 1 自定义 IP", { exact: true });
  const ip = page.getByLabel("槽位 1 底盘 IP", { exact: true });
  await expect(mode).not.toBeChecked();
  await expect(ip).toHaveAttribute("readonly", "");
  await id.fill("car9");
  await expect(ip).toHaveValue("10.1.1.89");
  await mode.focus();
  await mode.press("Space");
  await expect(mode).toBeChecked();
  await ip.fill("172.16.0.42");
  await id.fill("car10");
  await expect(ip).toHaveValue("172.16.0.42");
  await page.getByRole("button", { name: "保存草稿", exact: true }).click();
  const saved = await page.evaluate(() => JSON.parse(localStorage.getItem("swarm-lab-real-draft:v1") ?? "{}"));
  expect(saved.ipModes[0]).toBe("custom");
  await mode.uncheck();
  await expect(ip).toHaveValue("10.1.1.90");
  await page.getByRole("button", { name: "载入草稿", exact: true }).click();
  await expect(mode).toBeChecked();
  await expect(ip).toHaveValue("172.16.0.42");
  await page.getByRole("button", { name: "校验并应用真实配置", exact: true }).click();
  await expect(page.locator(".draft-state")).toContainText("当前配置已生效");
  await id.fill("car11");
  await expect(ip).toHaveValue("172.16.0.42");
  await mode.uncheck();
  await expect(ip).toHaveValue("10.1.1.91");
  expect(mock.commands).toHaveLength(0);
});

test("自定义 IP 等于自动地址时仍保留显式选择", async ({ page }) => {
  await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  const mode = page.getByLabel("槽位 1 自定义 IP", { exact: true });
  await mode.check();
  await page.getByRole("button", { name: "保存草稿", exact: true }).click();
  await mode.uncheck();
  await page.getByRole("button", { name: "载入草稿", exact: true }).click();
  await expect(mode).toBeChecked();
  await page.getByRole("button", { name: "校验并应用真实配置", exact: true }).click();
  await expect(mode).toBeChecked();
  await page.getByLabel("槽位 1 车辆编号", { exact: true }).fill("car9");
  await expect(page.getByLabel("槽位 1 底盘 IP", { exact: true })).toHaveValue("10.1.1.83");
});

test("非标准编号提示切换自定义 IP，通信分组编辑地址同步自定义模式", async ({ page }) => {
  await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByLabel("槽位 1 车辆编号", { exact: true }).fill("robot3");
  const apply = page.getByRole("button", { name: "校验并应用真实配置", exact: true });
  await expect(apply).toBeDisabled();
  await expect(page.locator("#real-mapping-help")).toContainText("勾选自定义 IP");
  await page.getByLabel("槽位 1 自定义 IP", { exact: true }).check();
  await expect(apply).toBeEnabled();
  await page.getByText("动捕与通信", { exact: true }).click();
  await page.getByLabel("robot3 底盘 IPv4", { exact: true }).fill("10.2.3.4");
  await expect(page.getByLabel("槽位 1 底盘 IP", { exact: true })).toHaveValue("10.2.3.4");
  await page.getByLabel("槽位 2 自定义 IP", { exact: true }).uncheck();
  await page.getByLabel("car6 底盘 IPv4", { exact: true }).fill("10.2.3.6");
  await expect(page.getByLabel("槽位 2 自定义 IP", { exact: true })).toBeChecked();
});

test("车辆编号独立预览包含八种状态", async ({ page }) => {
  await page.goto("/.hallmark/vehicle-id.preview.html");
  await expect(page.locator("input")).toHaveCount(8);
  await expect(page.locator('input[data-state="loading"]')).toBeDisabled();
  await expect(page.locator('input[aria-invalid="true"]')).toHaveCount(1);
  await expect(page.locator('input[data-state="success"]')).toHaveCount(1);
  await page.screenshot({ path: "test-results/real-vehicle-id-states.png", fullPage: true });
});

for (const width of [320, 375, 414, 768]) {
  test(`车辆编号编辑在 ${width}px 可用且没有遮挡`, async ({ page }) => {
    await mockDevice(page);
    await page.setViewportSize({ width, height: 900 });
    await page.goto("/");
    await page.getByRole("button", { name: "真实设备", exact: true }).click();
    await page.getByRole("button", { name: "配置面板", exact: true }).click();
    const input = page.getByLabel("槽位 3 车辆编号", { exact: true });
    await input.fill("car9");
    await input.focus();
    await input.scrollIntoViewIfNeeded();
    const geometry = await input.evaluate((el) => {
      const rect = el.getBoundingClientRect();
      return { left: rect.left, right: rect.right, height: rect.height,
        visible: document.elementFromPoint(rect.left + rect.width / 2, rect.top + rect.height / 2) === el,
        outline: parseFloat(getComputedStyle(el).outlineWidth) };
    });
    expect(geometry.left).toBeGreaterThanOrEqual(0);
    expect(geometry.right).toBeLessThanOrEqual(width);
    expect(geometry.height).toBeGreaterThanOrEqual(44);
    expect(geometry.visible).toBe(true);
    expect(geometry.outline).toBeGreaterThanOrEqual(2);
    await expect(input).toHaveValue("car9");
    await expect(page.getByLabel("槽位 3 底盘 IP", { exact: true })).toHaveValue("10.1.1.89");
    await expect(page.getByRole("button", { name: "校验并应用真实配置", exact: true })).toBeEnabled();
    await input.focus();
    await input.scrollIntoViewIfNeeded();
    expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
    const ipMode = page.getByLabel("槽位 3 自定义 IP", { exact: true });
    await ipMode.check();
    const ip = page.getByLabel("槽位 3 底盘 IP", { exact: true });
    await ip.fill("172.16.0.9");
    await ipMode.uncheck();
    await expect(ip).toHaveValue("10.1.1.89");
    await ip.scrollIntoViewIfNeeded();
    const ipGeometry = await ip.evaluate((el) => {
      const rect = el.getBoundingClientRect();
      return { left: rect.left, right: rect.right, height: rect.height,
        visible: document.elementFromPoint(rect.left + rect.width / 2, rect.top + rect.height / 2) === el };
    });
    expect(ipGeometry.left).toBeGreaterThanOrEqual(0);
    expect(ipGeometry.right).toBeLessThanOrEqual(width);
    expect(ipGeometry.height).toBeGreaterThanOrEqual(44);
    expect(ipGeometry.visible).toBe(true);
    const row = await page.locator(".real-vehicle-address-row").nth(2).evaluate((el) => {
      const inputs = [...el.querySelectorAll<HTMLInputElement>('input:not([type="checkbox"])')];
      const checkbox = el.querySelector<HTMLInputElement>('input[type="checkbox"]')!;
      const [id, ip] = inputs.map((input) => input.getBoundingClientRect());
      const label = checkbox.closest("label")!.getBoundingClientRect();
      return { idTop: id.top, ipTop: ip.top, idRight: id.right, ipLeft: ip.left,
        ipRight: ip.right, checkboxLeft: label.left, checkboxTop: label.top,
        checkboxRight: label.right, checkboxHeight: label.height };
    });
    expect(Math.abs(row.idTop - row.ipTop)).toBeLessThanOrEqual(1);
    expect(Math.abs(row.ipTop - row.checkboxTop)).toBeLessThanOrEqual(1);
    expect(row.idRight).toBeLessThanOrEqual(row.ipLeft);
    expect(row.ipRight).toBeLessThanOrEqual(row.checkboxLeft);
    expect(row.checkboxRight).toBeLessThanOrEqual(width);
    expect(row.checkboxHeight).toBeGreaterThanOrEqual(44);
    await expect(page.getByRole("combobox", { name: /IP 模式/ })).toHaveCount(0);
    await page.screenshot({ path: `test-results/real-vehicle-ids-${width}.png`, fullPage: true });
  });
}

test("真实模式使用配置目录和实车启停链路，停止后必须重新授权", async ({
  page,
}) => {
  const mock = await mockDevice(page);
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await expect(page.getByLabel("Python 实验配置", { exact: true })).toHaveValue(
    "bearing_three",
  );
  await expect(
    page.getByRole("button", { name: "启动实车实验", exact: true }),
  ).toBeDisabled();
  await expect(
    page.getByRole("button", { name: "地图选择 car3", exact: true }),
  ).toHaveCount(0);
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await expect(
    page.getByRole("button", { name: "地图选择 car3", exact: true }),
  ).toBeVisible();
  await page.getByRole("button", { name: "授权实车控制", exact: true }).click();
  await page.getByRole("button", { name: "启动实车实验", exact: true }).click();
  await expect(page.getByText("实车运行中", { exact: true })).toBeVisible();
  await page.getByRole("button", { name: "停止", exact: true }).click();
  await expect(
    page.getByRole("button", { name: "启动实车实验", exact: true }),
  ).toBeDisabled();
  await page.getByRole("button", { name: "急停", exact: true }).click();
  await page.getByRole("button", { name: "解除急停", exact: true }).click();
  await expect(
    page.getByRole("button", { name: "启动实车实验", exact: true }),
  ).toBeDisabled();
  expect(mock.commands.map((command) => command.action)).toEqual([
    "connect",
    "arm",
    "start",
    "stop",
    "estop",
    "clear-estop",
  ]);
  expect(errors).toEqual([]);
  await page.screenshot({
    path: "test-results/real-device-console.png",
    fullPage: true,
  });
});

test("真实配置编辑保留原始拓扑与函数标记，不能使用演示参数替代", async ({
  page,
}) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page
    .getByLabel("Python 实验配置", { exact: true })
    .selectOption("switch_subspace_six_line");
  await page.getByLabel("真实控制频率", { exact: true }).fill("30");
  await expect(
    page.getByRole("button", { name: "连接动捕", exact: true }),
  ).toBeDisabled();
  await page
    .getByRole("button", { name: "校验并应用真实配置", exact: true })
    .click();
  expect(mock.applied).toHaveLength(1);
  const submitted = mock.applied[0] as {
    module: string;
    config: typeof configs.bearing_three;
  };
  expect(submitted.module).toBe("switch_subspace_six_line");
  expect(submitted.config.runtime.control_hz).toBe(30);
  expect(submitted.config.topology).toEqual(
    configs.switch_subspace_six_line.topology,
  );
  expect(submitted.config.vehicles).toEqual(
    configs.switch_subspace_six_line.vehicles,
  );
  await page.getByText("完整真实配置 JSON", { exact: true }).click();
  await page
    .getByLabel("完整真实配置 JSON", { exact: true })
    .fill('{"runtime":null}');
  await expect(
    page.getByRole("button", { name: "校验并应用真实配置", exact: true }),
  ).toBeDisabled();
});

test("真实算法选择使用对应的反馈增益字段", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page
    .getByLabel("真实控制算法", { exact: true })
    .selectOption("bearing_projection");
  await page.getByLabel("真实编队反馈增益", { exact: true }).fill("0.9");
  await page
    .getByRole("button", { name: "校验并应用真实配置", exact: true })
    .click();
  const submitted = mock.applied[0] as { config: typeof configs.bearing_three };
  expect(submitted.config.algorithm).toBe("bearing_projection");
  expect(submitted.config.formation_control.projection_k_p).toBe(0.9);
  expect(submitted.config.formation_control.k_p).toBe(
    configs.bearing_three.formation_control.k_p,
  );
});

test("真实初始位置独立保存，复位发送世界系目标而非动画", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await expect(
    page.getByText("暂无匹配此车辆组的方案。", { exact: false }),
  ).toBeVisible();
  await page
    .getByRole("button", { name: "采集当前动捕位置", exact: true })
    .click();
  await page.getByRole("button", { name: "保存方案", exact: true }).click();
  const saved = await page.evaluate(() =>
    JSON.parse(localStorage.getItem("swarm-lab-real-presets:v1") ?? "[]"),
  );
  expect(saved).toHaveLength(1);
  expect(saved[0].positions[1].x).toBe(0.4);
  await expect(
    page.getByRole("button", { name: "执行实车复位", exact: true }),
  ).toBeDisabled();
  await page.getByRole("tab", { name: "实验配置", exact: true }).click();
  await page.getByRole("button", { name: "授权实车控制", exact: true }).click();
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await page.getByRole("button", { name: "执行实车复位", exact: true }).click();
  expect(mock.commands.at(-1)).toEqual({
    action: "reset",
    frame: "world",
    targets: saved[0].positions.map(
      ({ vehicleId, x, y }: { vehicleId: string; x: number; y: number }) => ({
        vehicleId,
        x,
        y,
      }),
    ),
  });
});

for (const width of [320, 375, 414, 768]) {
  test(`真实连接面板在 ${width}px 可操作`, async ({ page }) => {
    await mockDevice(page);
    await page.setViewportSize({ width, height: 900 });
    await page.goto("/");
    await page.getByRole("button", { name: "真实设备", exact: true }).click();
    await page.getByRole("button", { name: "配置面板", exact: true }).click();
    await expect(
      page.getByRole("heading", { name: "真实设备连接", exact: true }),
    ).toBeVisible();
    const connect = page.getByRole("button", { name: "连接动捕", exact: true });
    await expect(connect).toBeEnabled();
    await connect.click();
    await expect(
      page.getByRole("button", { name: "授权实车控制", exact: true }),
    ).toBeEnabled();
    expect(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    ).toBe(true);
    await page.screenshot({
      path: `test-results/real-device-${width}.png`,
      fullPage: true,
    });
  });
}

for (const algorithm of ["bearing", "bearing_projection"]) {
  test(`${algorithm} 角色编辑同步 JSON、保存草稿并通过真实配置校验`, async ({ page }) => {
    const mock = await mockDevice(page);
    mock.state.config.algorithm = algorithm;
    await page.goto("/");
    await page.getByRole("button", { name: "真实设备", exact: true }).click();
    const leader = page.getByLabel("car3 真实角色", { exact: true });
    const follower = page.getByLabel("car6 真实角色", { exact: true });
    await expect(leader).toHaveValue("leader");
    await expect(follower).toHaveValue("follower");
    await follower.selectOption("leader");
    await leader.selectOption("follower");
    await expect(page.locator(".draft-state")).toContainText("参数已修改");
    expect(mock.applied).toHaveLength(0);
    expect(mock.commands).toHaveLength(0);

    await page.getByText("完整真实配置 JSON", { exact: true }).click();
    const editor = page.getByLabel("完整真实配置 JSON", { exact: true });
    const draft = JSON.parse(await editor.inputValue());
    expect(draft.topology.leader_mask).toEqual([false, true, false]);
    expect(draft.vehicles.map((v: { role: string }) => v.role)).toEqual([
      "follower", "leader", "follower",
    ]);
    expect(draft.leader_target_velocities.car6).toEqual([0, 0, 0]);
    expect(draft.leader_target_velocities.car3).toEqual(
      configs.bearing_three.leader_target_velocities.car3,
    );
    expect(draft.topology.bearing_matrix).toEqual(configs.bearing_three.topology.bearing_matrix);
    draft.topology.leader_mask[2] = true;
    draft.vehicles[2].role = "leader";
    draft.leader_target_velocities.car7 = [0, 0, 0];
    await editor.fill(JSON.stringify(draft, null, 2));
    await expect(page.getByLabel("car7 真实角色", { exact: true })).toHaveValue("leader");
    await page.getByRole("button", { name: "保存草稿", exact: true }).click();
    await leader.selectOption("leader");
    await page.getByRole("button", { name: "载入草稿", exact: true }).click();
    await expect(leader).toHaveValue("follower");

    await page.getByRole("button", { name: "校验并应用真实配置", exact: true }).click();
    expect(mock.applied).toHaveLength(1);
    const submitted = mock.applied[0] as { module: string; config: unknown };
    const restored = JSON.parse(execFileSync("python3", ["-c", `
import json, sys
from swarm.web_bridge.configuration import configure, plain
value = json.load(sys.stdin)
print(json.dumps(plain(configure(value['module'], value['config']))))
`], { cwd: "..", input: JSON.stringify(submitted), encoding: "utf8" }));
    expect(restored.topology.leader_mask).toEqual([false, true, true]);
    expect(restored.leader_target_velocities.car6).toEqual([0, 0, 0]);
    expect(mock.commands).toHaveLength(0);
    await page.getByRole("button", { name: "连接动捕", exact: true }).click();
    await expect(leader).toBeDisabled();
    await expect(follower).toBeDisabled();
    await page.getByRole("button", { name: "断开设备", exact: true }).click();
    await expect(follower).toBeEnabled();
  });
}

test("真实角色读取有效掩码，子空间配置不显示 Bearing 角色选择", async ({ page }) => {
  const mock = await mockDevice(page);
  mock.state.config.vehicles[0].role = "follower";
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await expect(page.getByLabel("car3 真实角色", { exact: true })).toHaveValue("leader");
  await page.getByLabel("Python 实验配置", { exact: true }).selectOption("switch_subspace_six_line");
  await expect(page.locator(".real-role-field")).toHaveCount(0);
});

test("角色掩码无效时禁用下拉框并给出修复说明", async ({ page }) => {
  const mock = await mockDevice(page);
  mock.state.config.topology.leader_mask = [true];
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  const select = page.getByLabel("car6 真实角色", { exact: true });
  await expect(select).toBeDisabled();
  await expect(select).toHaveAttribute("aria-invalid", "true");
  await expect(page.locator("#real-role-help")).toContainText("检查 leader_mask 的数量和布尔值");
});

test("角色下拉框独立预览包含八种状态", async ({ page }) => {
  await page.goto("/.hallmark/role-select.preview.html");
  await expect(page.locator("select")).toHaveCount(8);
  await expect(page.locator('select[data-state="loading"]')).toBeDisabled();
  await expect(page.locator('select[aria-invalid="true"]')).toHaveCount(1);
  await expect(page.locator('select[data-state="success"]')).toHaveCount(1);
  await page.screenshot({ path: "test-results/real-role-states.png", fullPage: true });
});

for (const width of [320, 375, 414, 768]) {
  test(`真实角色下拉框在 ${width}px 可用且不被固定操作栏遮挡`, async ({ page }) => {
    await mockDevice(page);
    await page.setViewportSize({ width, height: 900 });
    await page.goto("/");
    await page.getByRole("button", { name: "真实设备", exact: true }).click();
    await page.getByRole("button", { name: "配置面板", exact: true }).click();
    const select = page.getByLabel("car6 真实角色", { exact: true });
    await select.selectOption("leader");
    await select.focus();
    await select.scrollIntoViewIfNeeded();
    await expect(select).toHaveValue("leader");
    const geometry = await select.evaluate((el) => {
      const rect = el.getBoundingClientRect();
      return {
        left: rect.left, right: rect.right, height: rect.height,
        outline: parseFloat(getComputedStyle(el).outlineWidth),
        visible: document.elementFromPoint(rect.left + rect.width / 2, rect.top + rect.height / 2) === el,
      };
    });
    expect(geometry.left).toBeGreaterThanOrEqual(0);
    expect(geometry.right).toBeLessThanOrEqual(width);
    expect(geometry.height).toBeGreaterThanOrEqual(44);
    expect(geometry.outline).toBeGreaterThanOrEqual(2);
    expect(geometry.visible).toBe(true);
    expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
    await page.screenshot({ path: `test-results/real-roles-${width}.png`, fullPage: true });
  });
}

test("真实接口不可用时不回退为模拟设备或允许启动", async ({ page }) => {
  await page.route("**/api/**", (route) =>
    route.fulfill({ status: 503, json: { error: "适配服务离线" } }),
  );
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await expect(page.getByRole("alert")).toContainText("适配服务离线");
  await expect(
    page.getByRole("button", { name: "启动实车实验", exact: true }),
  ).toBeDisabled();
  await expect(
    page.getByRole("button", { name: "地图选择 car3", exact: true }),
  ).toHaveCount(0);
});

test("常用参数默认折叠并继承 Python 配置值", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await expect(page.getByLabel("真实控制算法", { exact: true })).toBeVisible();
  await expect(page.locator(".real-parameter-group")).toHaveCount(7);
  await expect(page.locator(".real-parameter-group[open]")).toHaveCount(0);
  await page.getByText("实验运行", { exact: true }).click();
  await expect(
    page.getByLabel("实验持续时长 / s", { exact: true }),
  ).toHaveValue("");
  await expect(
    page.getByLabel("动捕丢失停车（实车模式固定启用）", { exact: true }),
  ).toBeDisabled();
  await page.getByText("动捕与通信", { exact: true }).click();
  await expect(page.getByLabel("动捕话题前缀", { exact: true })).toHaveValue(
    configs.bearing_three.runtime.mocap_prefix,
  );
  await expect(page.getByLabel("car3 底盘 IPv4", { exact: true })).toHaveValue(
    configs.bearing_three.vehicles[0].address,
  );
  await page.getByText("底盘控制与 PID", { exact: true }).click();
  await expect(page.getByLabel("底盘速度 PID Kp", { exact: true })).toHaveValue(
    String(configs.bearing_three.ground_vehicle_control.projected_speed_pid.kp),
  );
  expect(mock.applied).toHaveLength(0);
  expect(mock.commands).toHaveLength(0);
});

test("折叠参数提交到准确的配置层级并通过真实 Bridge 校验", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByText("实验运行", { exact: true }).click();
  await page.getByLabel("实验持续时长 / s", { exact: true }).fill("45");
  await page.getByText("编队算法参数", { exact: true }).click();
  await page.getByLabel("编队积分增益 Ki", { exact: true }).fill("0.25");
  await page
    .getByLabel("Bearing 向量模式", { exact: true })
    .selectOption("bearing_based");
  await page.getByText("动捕与通信", { exact: true }).click();
  await page.getByLabel("底盘 UDP 端口", { exact: true }).fill("12346");
  await page.getByLabel("car3 底盘 IPv4", { exact: true }).fill("10.1.1.93");
  await page.getByText("底盘控制与 PID", { exact: true }).click();
  await page.getByLabel("投影前视距离 / m", { exact: true }).fill("0.08");
  await page.getByLabel("底盘速度 PID Ki", { exact: true }).fill("0.2");
  await page.getByLabel("底盘速度 PID 输出限幅", { exact: true }).fill("");
  await page.getByText("位置闭环 PID", { exact: true }).click();
  await page.getByLabel("位置闭环 PID Kp", { exact: true }).fill("0.7");
  await page.getByText("避障参数", { exact: true }).click();
  await page.getByLabel("排斥增益", { exact: true }).fill("0.001");
  await page.getByText("数据记录与输出", { exact: true }).click();
  await page.getByLabel("保存实验数据", { exact: true }).uncheck();
  await page.getByLabel("记录频率 / Hz", { exact: true }).fill("8");
  await page
    .getByRole("button", { name: "校验并应用真实配置", exact: true })
    .click();
  const submitted = mock.applied[0] as {
    module: string;
    config: typeof configs.bearing_three;
  };
  expect(submitted.config.runtime.duration_s).toBe(45);
  expect(submitted.config.runtime.udp_port).toBe(12346);
  expect(submitted.config.vehicles[0].address).toBe("10.1.1.93");
  expect(submitted.config.formation_control.k_i).toBe(0.25);
  expect(submitted.config.formation_control.bearing_mode).toBe("bearing_based");
  expect(submitted.config.ground_vehicle_control.projected_speed_pid.ki).toBe(
    0.2,
  );
  expect(
    submitted.config.ground_vehicle_control.projected_speed_pid.output_limit,
  ).toBeNull();
  expect(submitted.config.ground_vehicle_control.projected_lookahead_m).toBe(
    0.08,
  );
  expect(submitted.config.leader_position_pid.kp).toBe(0.7);
  expect(submitted.config.obstacle_avoidance.repulsive_gain).toBe(0.001);
  expect(submitted.config.runtime.telemetry.record_enabled).toBe(false);
  expect(submitted.config.runtime.telemetry.record_hz).toBe(8);
  expect(submitted.config.topology).toEqual(configs.bearing_three.topology);
  const restored = JSON.parse(
    execFileSync(
      "python3",
      [
        "-c",
        `
import json,sys
from swarm.web_bridge.configuration import configure,plain
value=json.load(sys.stdin)
print(json.dumps(plain(configure(value['module'],value['config']))))
`,
      ],
      { cwd: "..", encoding: "utf8", input: JSON.stringify(submitted) },
    ),
  );
  expect(restored).toEqual(submitted.config);
});

test("PID 字段随底盘切换且不覆盖其他控制器参数", async ({ page }) => {
  const mock = await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByText("底盘控制与 PID", { exact: true }).click();
  await page
    .getByLabel("真实底盘控制器", { exact: true })
    .selectOption("mecanum");
  await expect(page.getByLabel("底盘速度 PID Kp", { exact: true })).toHaveValue(
    String(configs.bearing_three.ground_vehicle_control.mecanum_speed_pid.kp),
  );
  await expect(
    page.getByLabel("投影前视距离 / m", { exact: true }),
  ).toHaveCount(0);
  await page.getByLabel("底盘速度 PID Kp", { exact: true }).fill("1.8");
  await page
    .getByRole("button", { name: "校验并应用真实配置", exact: true })
    .click();
  const submitted = mock.applied[0] as { config: typeof configs.bearing_three };
  expect(submitted.config.ground_vehicle_control.mecanum_speed_pid.kp).toBe(
    1.8,
  );
  expect(submitted.config.ground_vehicle_control.projected_speed_pid).toEqual(
    configs.bearing_three.ground_vehicle_control.projected_speed_pid,
  );
  await page
    .getByLabel("真实底盘控制器", { exact: true })
    .selectOption("differential");
  await expect(page.getByLabel("底盘航向 PID Kp", { exact: true })).toHaveValue(
    String(configs.bearing_three.ground_vehicle_control.heading_pid.kp),
  );
});

test("JSON 与折叠控件双向同步，连接后锁定编辑", async ({ page }) => {
  await mockDevice(page);
  await page.goto("/");
  await page.getByRole("button", { name: "真实设备", exact: true }).click();
  await page.getByText("避障参数", { exact: true }).click();
  await page.getByLabel("排斥增益", { exact: true }).fill("0.002");
  await page.getByText("完整真实配置 JSON", { exact: true }).click();
  const editor = page.getByLabel("完整真实配置 JSON", { exact: true });
  const value = JSON.parse(await editor.inputValue());
  expect(value.obstacle_avoidance.repulsive_gain).toBe(0.002);
  value.obstacle_avoidance.vehicle_radius_m = 0.04;
  await editor.fill(JSON.stringify(value, null, 2));
  await expect(page.getByLabel("车辆半径 / m", { exact: true })).toHaveValue(
    "0.04",
  );
  await expect(page.locator(".real-parameter-group[open]")).toHaveCount(1);
  await page
    .getByRole("button", { name: "校验并应用真实配置", exact: true })
    .click();
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await expect(page.getByLabel("排斥增益", { exact: true })).toBeDisabled();
  await expect(editor).toBeDisabled();
  await page.getByText("数据记录与输出", { exact: true }).click();
  await expect(page.getByLabel("保存实验数据", { exact: true })).toBeDisabled();
});

for (const width of [320, 375, 414, 768]) {
  test(`折叠参数在 ${width}px 可展开编辑且无横向溢出`, async ({ page }) => {
    await mockDevice(page);
    await page.setViewportSize({ width, height: 900 });
    await page.goto("/");
    await page.getByRole("button", { name: "真实设备", exact: true }).click();
    await page.getByRole("button", { name: "配置面板", exact: true }).click();
    await page.getByText("底盘控制与 PID", { exact: true }).click();
    const kp = page.getByLabel("底盘速度 PID Kp", { exact: true });
    await kp.fill("1.3");
    await expect(kp).toHaveValue("1.3");
    const geometry = await kp.evaluate((el) => {
      const rect = el.getBoundingClientRect();
      return {
        left: rect.left,
        right: rect.right,
        height: rect.height,
        visible:
          document.elementFromPoint(
            rect.left + rect.width / 2,
            rect.top + rect.height / 2,
          ) === el,
      };
    });
    expect(geometry.left).toBeGreaterThanOrEqual(0);
    expect(geometry.right).toBeLessThanOrEqual(width);
    expect(geometry.height).toBeGreaterThanOrEqual(44);
    expect(geometry.visible).toBe(true);
    expect(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    ).toBe(true);
    await page.screenshot({
      path: `test-results/real-parameters-${width}.png`,
      fullPage: true,
    });
  });
}
