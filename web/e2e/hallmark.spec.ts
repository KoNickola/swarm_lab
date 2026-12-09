import { expect, test } from "@playwright/test";

for (const width of [320, 375, 414, 768]) {
  test(`Hallmark 布局在 ${width}px 保持操作可见`, async ({ page }) => {
    await page.setViewportSize({ width, height: 900 });
    await page.goto("/");
    await page.evaluate(() => document.fonts.ready);
    await expect(
      page.getByRole("heading", { name: "实验工作台", exact: true }),
    ).toBeVisible();
    const geometry = await page.evaluate(() => ({
      scrollWidth: document.documentElement.scrollWidth,
      viewport: innerWidth,
      controls: [
        ...document.querySelectorAll<HTMLElement>(
          ".experiment-control-buttons button,.mobile-toolbar button,.map-toolbar button,.source-toolbar button",
        ),
      ]
        .map((el) => ({
          rect: el.getBoundingClientRect(),
          hidden: getComputedStyle(el).display === "none",
          label: el.textContent?.trim(),
          fits: el.scrollWidth <= el.clientWidth,
        }))
        .filter(
          ({ rect, hidden }) => !hidden && rect.width > 0 && rect.height > 0,
        )
        .map(({ rect, label, fits }) => ({
          left: rect.left,
          right: rect.right,
          height: rect.height,
          label,
          fits,
        })),
    }));
    expect(geometry.scrollWidth).toBeLessThanOrEqual(geometry.viewport);
    for (const control of geometry.controls) {
      expect(control.left, control.label).toBeGreaterThanOrEqual(0);
      expect(control.right, control.label).toBeLessThanOrEqual(width);
      expect(control.height, control.label).toBeGreaterThanOrEqual(36);
      expect(control.fits, control.label).toBe(true);
    }
    await page.screenshot({
      path: `test-results/hallmark-${width}.png`,
      fullPage: true,
    });
  });
}

test("Hallmark 字体、令牌和减少动态效果设置可用", async ({ page }) => {
  await page.emulateMedia({ reducedMotion: "reduce" });
  await page.goto("/");
  await page.evaluate(() => document.fonts.ready);
  expect(
    await page.evaluate(() => document.fonts.check('14px "JetBrains Mono"')),
  ).toBe(true);
  expect(
    await page.evaluate(() =>
      document.fonts.check('700 24px "Noto Sans SC"', "实验工作台"),
    ),
  ).toBe(true);
  const style = await page.locator("h1").evaluate((el) => ({
    weight: getComputedStyle(el).fontWeight,
    size: parseFloat(getComputedStyle(el).fontSize),
    clip: getComputedStyle(document.documentElement).overflowX,
    token: getComputedStyle(document.documentElement)
      .getPropertyValue("--color-accent")
      .trim(),
  }));
  expect(style.weight).toBe("700");
  expect(style.size).toBeGreaterThanOrEqual(24);
  expect(style.clip).toBe("clip");
  expect(style.token).toMatch(/^oklch/);
  await page.getByRole("button", { name: "急停", exact: true }).focus();
  const focus = await page
    .getByRole("button", { name: "急停", exact: true })
    .evaluate((el) => getComputedStyle(el).outlineWidth);
  expect(parseFloat(focus)).toBeGreaterThanOrEqual(2);
});
