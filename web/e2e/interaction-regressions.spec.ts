import { expect, test, type Page } from "@playwright/test";

test("快捷导航文字、选中状态与键盘焦点一致", async ({ page }) => {
  await page.goto("/");
  const rail = page.getByRole("complementary", { name: "主导航" });
  const config = rail.getByRole("button", { name: "实验工作台", exact: true });
  const analysis = rail.getByRole("button", {
    name: "实验数据分析（暂未开放）",
    exact: true,
  });
  await expect(config.getByText("实验工作台")).toBeVisible();
  await expect(analysis.getByText("数据分析")).toBeVisible();
  await expect(analysis).toBeDisabled();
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

for (const width of [320, 375, 414, 768, 1512]) {
  test(`拓扑阶段控件在 ${width}px 不重叠且可聚焦`, async ({ page }) => {
    await page.setViewportSize({ width, height: 1050 });
    await page.goto("/");
    if (width <= 1100) {
      await page.getByRole("button", { name: "配置面板", exact: true }).click();
    }
    await page
      .getByLabel("实验模板", { exact: true })
      .selectOption("switching");
    await page
      .getByRole("button", { name: "子空间与拓扑", exact: true })
      .click();
    const name = page.getByLabel("阶段 1 名称", { exact: true });
    await name.scrollIntoViewIfNeeded();
    await name.focus();
    const rows = await page.locator(".stage-row").evaluateAll((elements) =>
      elements.map((row) => {
        const name = row.querySelector<HTMLInputElement>("input")!;
        const fields = row.querySelector<HTMLElement>(".stage-fields")!;
        const nameRect = name.getBoundingClientRect();
        const fieldRect = fields.getBoundingClientRect();
        const timeRect = fields.querySelector("input")!.getBoundingClientRect();
        const patternRect = fields
          .querySelector("select")!
          .getBoundingClientRect();
        return {
          gap: fieldRect.top - nameRect.bottom,
          timeRight: timeRect.right,
          patternLeft: patternRect.left,
        };
      }),
    );
    for (const row of rows) {
      expect(row.gap).toBeGreaterThanOrEqual(12);
      expect(row.patternLeft - row.timeRight).toBeGreaterThanOrEqual(12);
    }
    const uncovered = await name.evaluate((el) => {
      const rect = el.getBoundingClientRect();
      return (
        document.elementFromPoint(
          rect.left + rect.width / 2,
          rect.top + rect.height / 2,
        ) === el
      );
    });
    expect(uncovered).toBe(true);
    const pattern = page.getByLabel("阶段 1 连接图", { exact: true });
    await pattern.focus();
    await expect(pattern).toBeFocused();
    expect(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    ).toBe(true);
    await name.focus();
    await page.screenshot({
      path: `test-results/topology-fixed-${width}.png`,
      fullPage: true,
    });
  });
}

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
    page.getByRole("button", { name: "执行演示", exact: true }),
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
    page.getByRole("button", { name: "执行演示", exact: true }),
  ).toHaveCount(0);
});

test("地图画布和标签拦截右键菜单，地图以外保留默认菜单", async ({ page }) => {
  await page.goto("/");
  await dragMap(page, "right");
  const prevented = await page.evaluate(() => {
    return [".three-mount canvas", ".body-map-label", ".page-heading"].map(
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
