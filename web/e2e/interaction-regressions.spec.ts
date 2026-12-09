import { expect, test, type Page } from "@playwright/test";

test("快捷导航文字、选中状态与键盘焦点一致", async ({ page }) => {
  await page.goto("/");
  const rail = page.getByRole("complementary", { name: "主导航" });
  const config = rail.getByRole("button", { name: "实验工作台", exact: true });
  const analysis = rail.getByRole("button", {
    name: "数据分析",
    exact: true,
  });
  await expect(config.getByText("实验工作台")).toBeVisible();
  await expect(analysis.getByText("数据分析")).toBeVisible();
  await expect(analysis).toBeEnabled();
  await expect(config).toHaveAttribute("aria-current", "page");
  await expect(
    rail.getByRole("button", { name: "初始位置方案", exact: true }),
  ).toHaveCount(0);
  await expect(
    rail.getByRole("button", { name: "查看操作记录", exact: true }),
  ).toHaveCount(0);
  await page.getByRole("tab", { name: "初始位置", exact: true }).click();
  await expect(
    page.getByRole("tab", { name: "初始位置", exact: true }),
  ).toHaveAttribute("aria-selected", "true");
  await config.focus();
  await page.keyboard.press("Tab");
  await page.keyboard.press("Shift+Tab");
  const focus = await config.evaluate((el) => ({
    visible: el.matches(":focus-visible"),
    width: parseFloat(getComputedStyle(el).outlineWidth),
    offset: parseFloat(getComputedStyle(el).outlineOffset),
  }));
  expect(focus.visible).toBe(true);
  expect(focus.width).toBeGreaterThanOrEqual(2);
  expect(focus.offset).toBeLessThan(0);
  await config.click();
  await expect(
    page.getByRole("tab", { name: "实验配置", exact: true }),
  ).toHaveAttribute("aria-selected", "true");
});

async function dragMap(
  page: Page,
  button: "left" | "middle" | "right",
  shift = false,
) {
  const canvas = page.locator(".three-mount canvas");
  await expect(canvas).toBeVisible();
  const label = page.getByRole("button", {
    name: "地图选择 car3",
    exact: true,
  });
  const before = await label.boundingBox();
  const bounds = await canvas.boundingBox();
  if (!bounds || !before) throw new Error("地图或车辆标签无尺寸");
  if (shift) await page.keyboard.down("Shift");
  await page.mouse.move(bounds.x + 45, bounds.y + bounds.height * 0.6);
  await page.mouse.down({ button });
  await page.mouse.move(bounds.x + 110, bounds.y + bounds.height * 0.6 + 25, {
    steps: 12,
  });
  await page.mouse.up({ button });
  if (shift) await page.keyboard.up("Shift");
  await expect
    .poll(async () => {
      const after = await label.boundingBox();
      return after ? Math.hypot(after.x - before.x, after.y - before.y) : 0;
    })
    .toBeGreaterThan(10);
}

test("二维左键、三维 Shift 和中键平移，不触发目标选择", async ({ page }) => {
  await page.goto("/");
  await dragMap(page, "left");
  await expect(
    page.getByRole("button", { name: "执行仿真移动", exact: true }),
  ).toHaveCount(0);
  await page.getByRole("button", { name: "重置地图视角", exact: true }).click();
  await page.getByRole("button", { name: "3D", exact: true }).click();
  await dragMap(page, "left", true);
  await page.getByRole("button", { name: "重置地图视角", exact: true }).click();
  await dragMap(page, "middle");
  await page.getByRole("button", { name: "重置地图视角", exact: true }).click();
  await page.getByRole("button", { name: "2D", exact: true }).click();
  await page.getByRole("button", { name: "选择目标", exact: true }).click();
  await dragMap(page, "middle");
  await expect(
    page.getByRole("button", { name: "执行仿真移动", exact: true }),
  ).toHaveCount(0);
});

test("地图画布和标签拦截右键菜单，地图以外保留默认菜单", async ({ page }) => {
  await page.goto("/");
  await dragMap(page, "right");
  const prevented = await page.evaluate(() => {
    return [".three-mount canvas", ".body-map-label", ".topbar"].map(
      (selector) => {
        const event = new MouseEvent("contextmenu", {
          bubbles: true,
          cancelable: true,
          button: 2,
        });
        const element = document.querySelector(selector);
        if (!element) throw new Error(`Missing context target: ${selector}`);
        element.dispatchEvent(event);
        return event.defaultPrevented;
      },
    );
  });
  expect(prevented).toEqual([true, true, false]);
});
