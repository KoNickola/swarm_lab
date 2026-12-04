import { expect, test } from "@playwright/test";

test("时间函数控件独立预览包含八种状态", async ({ page }) => {
  await page.goto("/.hallmark/time-function.preview.html");
  await expect(page.locator("input")).toHaveCount(8);
  await expect(page.locator('input[data-state="loading"]')).toBeDisabled();
  await expect(page.locator('input[aria-invalid="true"]')).toHaveValue("-1");
  await expect(page.locator('input[data-state="success"]')).toHaveValue("5");
  await page.screenshot({ path: "test-results/time-function-states.png", fullPage: true });
});
