import { execFileSync } from "node:child_process";
import { expect, test, type Page } from "@playwright/test";

async function exportConfig(page: Page) {
  const downloading = page.waitForEvent("download");
  await page.getByRole("button", { name: "导出 JSON", exact: true }).click();
  const download = await downloading;
  const path = await download.path();
  if (!path) throw new Error("未找到导出的配置文件");
  return path;
}

const configs = JSON.parse(execFileSync("python3", ["-c", `
import json
from swarm.web_bridge.configuration import configure, plain
print(json.dumps({name: plain(configure(name)) for name in ['flyingwing', 'switch_subspace_four_line', 'subspace_four_square', 'subspace_seven', 'subspace_four_rectangle', 'subspace_two_x', 'subspace_two_y']}))
`], { cwd: "..", encoding: "utf8" }));

async function mockTasks(page: Page) {
  const applied: any[] = [];
  const commands: string[] = [];
  const state = {
    schemaVersion: 1, experimentMode: "simulation", configModule: "flyingwing", config: structuredClone(configs.flyingwing),
    revision: 1, connected: false, armed: false, mode: "idle", elapsed: 0,
    stage: null, edges: [], events: [], fault: "", motion: null, leaseOwner: "",
    monitorOnly: true, worldFrame: "world", arenaLimit: 2, mocapTimeoutS: 0.5, leaseTimeoutS: 2,
    bodies: configs.flyingwing.vehicles.map((vehicle: { vehicle_id: string; role: string }, i: number) => ({
      id: vehicle.vehicle_id, role: vehicle.role, x: i * 0.1, y: 0, z: 0, yaw: 0,
      vx: 0, vy: 0, online: false, tracked: false, frameId: "world", udpSent: null, trail: [],
    })),
  };
  await page.route("**/api/**", async (route) => {
    const request = route.request();
    const url = new URL(request.url());
    const body = request.method() === "POST" ? request.postDataJSON() : {};
    let result: unknown = state;
    if (url.pathname === "/api/session") result = { schemaVersion: 1, token: "task-test" };
    if (url.pathname === "/api/catalog") result = { configs: Object.entries(configs).map(([module, config]: [string, any]) => ({
      module, name: config.name, vehicleIds: config.vehicles.map((vehicle: any) => vehicle.vehicle_id),
    })) };
    if (url.pathname === "/api/config") result = { module: url.searchParams.get("module"), config: configs[url.searchParams.get("module")!] };
    if (url.pathname === "/api/configure") {
      try {
        state.config = JSON.parse(execFileSync("python3", ["-c", `
import json, sys
from swarm.web_bridge.configuration import configure, plain
value = json.load(sys.stdin)
print(json.dumps(plain(configure(value['module'], value['config']))))
`], { cwd: "..", input: JSON.stringify(body), encoding: "utf8", stdio: ["pipe", "pipe", "pipe"] }));
        state.configModule = body.module;
        state.revision++;
        applied.push(structuredClone(body));
      } catch (error) {
        await route.fulfill({ status: 409, json: { error: String(error) } });
        return;
      }
    }
    if (url.pathname === "/api/heartbeat") result = { ok: true };
    if (url.pathname === "/api/command") {
      if (body.action === "switch-experiment") state.experimentMode = body.mode;
      else commands.push(body.action);
      if (body.action === "connect") state.connected = true;
      if (body.action === "disconnect") state.connected = false;
    }
    await route.fulfill({ json: result });
  });
  return { applied, commands, state };
}

async function openTasks(page: Page, module = "flyingwing", mobile = false) {
  await page.goto("/");
  await page.getByRole("button", { name: "真实实验", exact: true }).click();
  if (mobile) await page.getByRole("button", { name: "配置面板", exact: true }).click();
  if (module !== "flyingwing") await page.getByLabel("Python 实验配置", { exact: true }).selectOption(module);
  await page.getByText("任务运动设计", { exact: true }).click();
}

test("原始任务树可编辑目标、坐标轴和超时，JSON 恢复后经真实 Bridge 应用", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page);
  await expect(page.getByLabel("启用闭环目标任务", { exact: true })).toBeChecked();
  await page.getByRole("button", { name: /选择任务 .*节点位置.*anchor/ }).click();
  const x = page.getByLabel("目标坐标 X / m", { exact: true });
  await expect(x).toHaveValue("0");
  await x.fill("0.35");
  await page.getByLabel("位置控制坐标轴", { exact: true }).selectOption("0");
  await expect(page.getByLabel("目标坐标 Y / m", { exact: true })).toHaveCount(0);
  await page.getByLabel("目标超时 / s", { exact: true }).fill("");
  await page.getByLabel("目标权重", { exact: true }).fill("2.4");
  const exported = await exportConfig(page);
  await x.fill("0.8");
  await page.getByLabel("导入实验配置文件", { exact: true }).setInputFiles(exported);
  await expect(x).toHaveValue("0.35");
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  const goal = mock.state.config.subspace_control.task_feedback.program.children[0].children[0];
  expect(goal.target).toEqual([0.35]);
  expect(goal.axes).toEqual([0]);
  expect(goal.timeout_s).toBeNull();
  expect(goal.weight).toBe(2.4);
  expect(mock.commands).toEqual([]);
});

test("无模态配置可启用任务并添加、重排、转换和删除嵌套节点", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "switch_subspace_four_line");
  await page.getByLabel("启用闭环目标任务", { exact: true }).check();
  await page.getByLabel("新增任务类型", { exact: true }).selectOption("parallel");
  await page.getByRole("button", { name: "添加任务", exact: true }).click();
  const apply = page.getByRole("button", { name: "校验并应用实验配置", exact: true });
  await expect(apply).toBeDisabled();
  await page.getByLabel("新增任务类型", { exact: true }).selectOption("node_position");
  await page.getByRole("button", { name: "添加任务", exact: true }).click();
  await page.getByLabel("目标坐标 X / m", { exact: true }).fill("0.4");
  await page.getByLabel("新增任务类型", { exact: true }).selectOption("delay");
  await page.getByRole("button", { name: "添加任务", exact: true }).click();
  await page.getByRole("button", { name: "上移", exact: true }).click();
  await page.getByRole("button", { name: "删除任务", exact: true }).click();
  await page.getByLabel("所选任务类型", { exact: true }).selectOption("sequence");
  await expect(apply).toBeEnabled();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(1);
  const control = mock.state.config.subspace_control;
  expect(control.modes).toHaveLength(2);
  expect(control.coefficients).toEqual([]);
  expect(control.task_feedback.program.children[1].kind).toBe("sequence");
  expect(control.task_feedback.program.children[1].children[0].target).toEqual([0.4, 0]);
  await page.getByLabel("启用闭环目标任务", { exact: true }).uncheck();
  await page.getByLabel("模态 1 固定系数", { exact: true }).fill("0.05");
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(2);
  expect(mock.state.config.subspace_control.coefficients).toEqual([0.05, 0]);
  expect(mock.state.config.subspace_control.task_feedback).toBeNull();
  expect(mock.commands).toEqual([]);
});

test("投影轴校验和完整 JSON 与任务控件双向同步", async ({ page }) => {
  await mockTasks(page);
  await openTasks(page);
  await page.getByRole("button", { name: /选择任务 .*投影间距.*left_span/ }).click();
  const axis = page.getByLabel("投影轴 X", { exact: true });
  await axis.fill("0");
  const apply = page.getByRole("button", { name: "校验并应用实验配置", exact: true });
  await expect(apply).toBeDisabled();
  await expect(page.locator(".task-error")).toContainText("非零向量");
  await axis.fill("1");
  await page.getByLabel("目标距离 / m", { exact: true }).fill("0.75");
  await page.getByText("完整实验配置 JSON", { exact: true }).click();
  const editor = page.getByLabel("完整实验配置 JSON", { exact: true });
  const value = JSON.parse(await editor.inputValue());
  const goal = value.subspace_control.task_feedback.program.children[0].children[1].children[1].children[0];
  expect(goal.target).toBe(0.75);
  goal.target = 0.9;
  await editor.fill(JSON.stringify(value, null, 2));
  await expect(page.getByLabel("目标距离 / m", { exact: true })).toHaveValue("0.9");
  await expect(apply).toBeEnabled();
});

test("时间函数引用保留，切换闭环任务后可恢复原系数", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  const enabled = page.getByLabel("启用闭环目标任务", { exact: true });
  await expect(enabled).not.toBeChecked();
  await expect(page.getByLabel("模态 1系数类型", { exact: true })).toHaveValue("segments");
  await expect(page.getByLabel("模态 1时间段 2系数", { exact: true })).toHaveValue("-0.2");
  await enabled.check();
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  await enabled.uncheck();
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(2);
  expect(mock.state.config.subspace_control.coefficients).toEqual(configs.subspace_four_square.subspace_control.coefficients);
  expect(mock.state.config.subspace_control.task_feedback).toBeNull();
});

test("数字编辑可清空零值并逐键输入小数和负数", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  await page.getByLabel("模态 1系数类型", { exact: true }).selectOption("fixed");
  const coefficient = page.getByLabel("模态 1 固定系数", { exact: true });
  await expect(coefficient).toHaveValue("0");
  await coefficient.press("End");
  await coefficient.press("Backspace");
  await expect(coefficient).toHaveValue("");
  await coefficient.pressSequentially("0.25");
  await expect(coefficient).toHaveValue("0.25");

  await coefficient.fill("0");
  await coefficient.press("End");
  await coefficient.pressSequentially(".125");
  await expect(coefficient).toHaveValue("0.125");
  await coefficient.press("ControlOrMeta+a");
  await coefficient.pressSequentially("-0.05");
  await expect(coefficient).toHaveValue("-0.05");
  await coefficient.press("ControlOrMeta+a");
  await coefficient.press("Backspace");
  await expect(coefficient).toHaveValue("");
  await coefficient.press("Tab");
  await expect(coefficient).toHaveValue("-0.05");

  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.applied[0].config.subspace_control.coefficients[0]).toBe(-0.05);
});

test("分段时间函数校验、JSON 导入导出与闭环切换后仍可经 Bridge 应用", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  const type = page.getByLabel("模态 1系数类型", { exact: true });
  await type.selectOption("fixed");
  await type.selectOption("segments");
  await page.getByLabel("模态 1时间段 1开始 / s", { exact: true }).fill("1");
  await page.getByLabel("模态 1时间段 1结束 / s", { exact: true }).fill("3");
  await page.getByLabel("模态 1时间段 1系数", { exact: true }).fill("0.15");
  await page.getByLabel("模态 1循环周期 / s", { exact: true }).fill("5");
  await expect(page.getByRole("img", { name: "模态 1时间函数预览", exact: true })).toBeVisible();
  await page.getByRole("button", { name: "添加时间段", exact: true }).click();
  const mode = page.locator(".time-mode").first();
  await mode.locator(".time-segment").nth(1).locator("summary").click();
  await page.getByLabel("模态 1时间段 2开始 / s", { exact: true }).fill("2");
  const apply = page.getByRole("button", { name: "校验并应用实验配置", exact: true });
  await expect(apply).toBeDisabled();
  await page.getByLabel("模态 1时间段 2开始 / s", { exact: true }).fill("3");
  await page.getByLabel("模态 1时间段 2结束 / s", { exact: true }).fill("5");
  await page.getByLabel("模态 1时间段 2系数", { exact: true }).fill("-0.15");
  await page.getByLabel("模态 1时间段 2渐变曲线", { exact: true }).selectOption("linear");
  await page.getByLabel("模态 1时间段 2渐变 / s", { exact: true }).fill("0.25");
  await expect(apply).toBeEnabled();
  const exported = await exportConfig(page);
  await type.selectOption("fixed");
  await page.getByLabel("导入实验配置文件", { exact: true }).setInputFiles(exported);
  await expect(type).toHaveValue("segments");
  const downloadPromise = page.waitForEvent("download");
  await page.getByRole("button", { name: "导出 JSON", exact: true }).click();
  const download = await downloadPromise;
  const path = await download.path();
  expect(path).toBeTruthy();
  await type.selectOption("sine");
  await page.getByLabel("导入实验配置文件", { exact: true }).setInputFiles(path!);
  await expect(type).toHaveValue("segments");
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(1);
  const spec = structuredClone(mock.state.config.subspace_control.coefficients[0]);
  expect(spec.$time_function.segments[1].value).toBe(-0.15);
  expect(spec.$time_function.repeat_s).toBe(5);
  await page.getByRole("img", { name: "模态 1时间函数预览", exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: "test-results/time-functions-desktop.png", fullPage: true });
  await page.getByLabel("启用闭环目标任务", { exact: true }).check();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(2);
  await page.getByLabel("启用闭环目标任务", { exact: true }).uncheck();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(3);
  expect(mock.state.config.subspace_control.coefficients[0]).toEqual(spec);
  await page.reload();
  await page.getByRole("button", { name: "真实实验", exact: true }).click();
  await page.getByText("任务运动设计", { exact: true }).click();
  await expect(page.getByLabel("模态 1系数类型", { exact: true })).toHaveValue("segments");
  expect(mock.commands).toEqual([]);
});

test("正弦参数与 JSON 同步、可恢复 Python 引用，监测期间时间函数可编辑", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  const type = page.getByLabel("模态 1系数类型", { exact: true });
  await type.selectOption("sine");
  await page.getByLabel("模态 1振幅", { exact: true }).fill("0.08");
  await page.getByLabel("模态 1周期 / s", { exact: true }).fill("0");
  const apply = page.getByRole("button", { name: "校验并应用实验配置", exact: true });
  await expect(apply).toBeDisabled();
  await page.getByLabel("模态 1周期 / s", { exact: true }).fill("6");
  await page.getByLabel("模态 1相位 / rad", { exact: true }).fill("1.2");
  await page.getByText("完整实验配置 JSON", { exact: true }).click();
  const editor = page.getByLabel("完整实验配置 JSON", { exact: true });
  const raw = JSON.parse(await editor.inputValue());
  expect(raw.subspace_control.coefficients[0].$time_function.amplitude).toBe(0.08);
  raw.subspace_control.coefficients[0].$time_function.offset = 0.02;
  await editor.fill(JSON.stringify(raw));
  await expect(page.getByLabel("模态 1偏置", { exact: true })).toHaveValue("0.02");
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.state.config.subspace_control.coefficients[0].$time_function.period_s).toBe(6);
  await page.getByRole("button", { name: "模态 1恢复配置中的时间函数", exact: true }).click();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(2);
  expect(mock.state.config.subspace_control.coefficients[0]).toEqual(configs.subspace_four_square.subspace_control.coefficients[0]);
  await type.selectOption("sine");
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(3);
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await expect(type).toBeEnabled();
  await expect(page.getByLabel("模态 1振幅", { exact: true })).toBeEnabled();
  expect(mock.commands).toEqual(["connect"]);
});

test("畸形时间段在 JSON 编辑时提示校验错误，修正类型后可继续配置", async ({ page }) => {
  await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  await page.getByText("完整实验配置 JSON", { exact: true }).click();
  const editor = page.getByLabel("完整实验配置 JSON", { exact: true });
  const config = JSON.parse(await editor.inputValue());
  config.subspace_control.coefficients[0] = { $time_function: { kind: "segments", repeat_s: null,
    segments: [{ start_s: { invalid: true }, end_s: 3, value: 0.1, ramp_s: 0.2, curve: "cosine" }] } };
  await editor.fill(JSON.stringify(config));
  await expect(page.getByRole("button", { name: "校验并应用实验配置", exact: true })).toBeDisabled();
  await expect(page.locator(".task-error")).toContainText("数值必须有限");
  await page.getByLabel("模态 1系数类型", { exact: true }).selectOption("fixed");
  await expect(page.getByLabel("模态 1 固定系数", { exact: true })).toHaveValue("0");
  await expect(page.getByRole("button", { name: "校验并应用实验配置", exact: true })).toBeEnabled();
});

test("原 Python 分段函数直接载入原参数，编辑、恢复与应用不改变其他模态", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_four_square");
  const type = page.getByLabel("模态 1系数类型", { exact: true });
  await expect(type).toHaveValue("segments");
  await expect(type.locator("option")).not.toContainText(["原 Python 函数"]);
  await expect(page.getByLabel("模态 1时间段 1开始 / s", { exact: true })).toHaveValue("0");
  await expect(page.getByLabel("模态 1时间段 1结束 / s", { exact: true })).toHaveValue("5");
  await expect(page.getByLabel("模态 1时间段 2开始 / s", { exact: true })).toHaveValue("5");
  await expect(page.getByLabel("模态 1时间段 2结束 / s", { exact: true })).toHaveValue("8");
  const speed = page.getByLabel("模态 1时间段 2系数", { exact: true });
  await expect(speed).toHaveValue("-0.2");
  await type.selectOption("segments");
  await expect(speed).toHaveValue("-0.2");
  await speed.fill("-0.12");
  await page.getByRole("button", { name: "模态 1恢复配置中的时间函数", exact: true }).click();
  await expect(speed).toHaveValue("-0.2");
  await speed.fill("-0.12");
  const exported = await exportConfig(page);
  await speed.fill("-0.08");
  await page.getByLabel("导入实验配置文件", { exact: true }).setInputFiles(exported);
  await expect(speed).toHaveValue("-0.12");
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.state.config.subspace_control.coefficients[0].$time_function.segments[1].value).toBe(-0.12);
  expect(mock.state.config.subspace_control.coefficients.slice(1)).toEqual(configs.subspace_four_square.subspace_control.coefficients.slice(1));
  await page.getByRole("img", { name: "模态 1时间函数预览", exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: "test-results/time-source-desktop.png", fullPage: true });
  expect(mock.commands).toEqual([]);
});

test("持续运行末段可编辑，循环校验明确，平移函数保留时间偏移", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_seven");
  const end = page.getByLabel("模态 1时间段 2结束 / s", { exact: true });
  await expect(end).toHaveValue("");
  await expect(page.getByLabel("模态 1时间段 2开始 / s", { exact: true })).toHaveValue("5");
  await expect(page.getByLabel("模态 1时间段 2系数", { exact: true })).toHaveValue("0.2");
  await page.getByLabel("模态 1循环周期 / s", { exact: true }).fill("12");
  const apply = page.getByRole("button", { name: "校验并应用实验配置", exact: true });
  await expect(apply).toBeDisabled();
  await expect(page.locator(".task-error")).toContainText("最后一段");
  await end.fill("10");
  await expect(apply).toBeEnabled();
  await apply.click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.state.config.subspace_control.coefficients[0].$time_function.repeat_s).toBe(12);
  await page.getByLabel("Python 实验配置", { exact: true }).selectOption("subspace_four_rectangle");
  await page.getByText("任务运动设计", { exact: true }).click();
  await page.locator(".time-mode").nth(1).locator(":scope > summary").click();
  await expect(page.getByLabel("模态 2时间段 2开始 / s", { exact: true })).toHaveValue("20");
  await expect(page.getByLabel("模态 2时间段 2结束 / s", { exact: true })).toHaveValue("23");
});

test("切换同名实验模块后，恢复函数使用当前模块的来源", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page, "subspace_two_x");
  await page.getByLabel("模态 1时间段 2系数", { exact: true }).fill("0.11");
  await page.getByLabel("Python 实验配置", { exact: true }).selectOption("subspace_two_y");
  await page.getByText("任务运动设计", { exact: true }).click();
  const speed = page.getByLabel("模态 1时间段 2系数", { exact: true });
  await expect(speed).toHaveValue("0.2");
  await speed.fill("0.12");
  await page.getByRole("button", { name: "模态 1恢复配置中的时间函数", exact: true }).click();
  await expect(speed).toHaveValue("0.2");
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.state.config.subspace_control.coefficients).toEqual(configs.subspace_two_y.subspace_control.coefficients);
});

for (const width of [320, 375, 414, 768]) {
  test(`时间函数在 ${width}px 可编辑且无横向溢出或遮挡`, async ({ page }) => {
    await mockTasks(page);
    await page.setViewportSize({ width, height: 900 });
    await openTasks(page, "subspace_four_square", true);
    await page.getByLabel("模态 1系数类型", { exact: true }).selectOption("segments");
    const input = page.getByLabel("模态 1时间段 1系数", { exact: true });
    await input.fill("0.08");
    await input.focus();
    await input.scrollIntoViewIfNeeded();
    const bounds = await input.evaluate((el) => {
      const r = el.getBoundingClientRect();
      return { left: r.left, right: r.right, height: r.height,
        outline: parseFloat(getComputedStyle(el).outlineWidth),
        visible: document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2) === el };
    });
    expect(bounds.left).toBeGreaterThanOrEqual(0);
    expect(bounds.right).toBeLessThanOrEqual(width);
    expect(bounds.height).toBeGreaterThanOrEqual(44);
    expect(bounds.outline).toBeGreaterThanOrEqual(2);
    expect(bounds.visible).toBe(true);
    expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
    await page.screenshot({ path: `test-results/time-functions-${width}.png`, fullPage: true });
  });
}

test("释放目标可逐字输入多个 ID，监测期间任务参数可编辑", async ({ page }) => {
  const mock = await mockTasks(page);
  await openTasks(page);
  await page.getByLabel("新增任务类型", { exact: true }).selectOption("release");
  await page.getByRole("button", { name: "添加任务", exact: true }).click();
  const ids = page.getByLabel("释放目标 ID（逗号分隔）", { exact: true });
  await ids.pressSequentially("anchor,left_span");
  await expect(ids).toHaveValue("anchor,left_span");
  await page.getByRole("button", { name: "校验并应用实验配置", exact: true }).click();
  await expect.poll(() => mock.applied.length).toBe(1);
  expect(mock.state.config.subspace_control.task_feedback.program.children.at(-1).goal_ids).toEqual(["anchor", "left_span"]);
  await page.getByRole("button", { name: "连接动捕", exact: true }).click();
  await expect(page.getByLabel("启用闭环目标任务", { exact: true })).toBeEnabled();
  await page.getByRole("button", { name: /选择任务 .*节点位置.*anchor/ }).click();
  await expect(page.getByLabel("目标坐标 X / m", { exact: true })).toBeEnabled();
  expect(mock.commands).toEqual(["connect"]);
});

for (const width of [320, 375, 414, 768]) {
  test(`任务运动设计在 ${width}px 可编辑且无横向溢出或遮挡`, async ({ page }) => {
    await mockTasks(page);
    await page.setViewportSize({ width, height: 900 });
    await openTasks(page, "flyingwing", true);
    await page.getByRole("button", { name: /选择任务 .*节点位置.*anchor/ }).click();
    const x = page.getByLabel("目标坐标 X / m", { exact: true });
    await x.fill("0.45");
    await x.focus();
    await x.scrollIntoViewIfNeeded();
    const rect = await x.evaluate((el) => {
      const r = el.getBoundingClientRect();
      return { left: r.left, right: r.right, height: r.height,
        outline: parseFloat(getComputedStyle(el).outlineWidth),
        visible: document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2) === el };
    });
    expect(rect.left).toBeGreaterThanOrEqual(0);
    expect(rect.right).toBeLessThanOrEqual(width);
    expect(rect.height).toBeGreaterThanOrEqual(44);
    expect(rect.outline).toBeGreaterThanOrEqual(2);
    expect(rect.visible).toBe(true);
    expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
    await page.screenshot({ path: `test-results/task-motion-${width}.png`, fullPage: true });
  });
}
