import { expect, test } from "@playwright/test";

test("回放中位置重合的两个刚体标签错开显示", async ({ page }) => {
  const record = {
    run_id: "nearby",
    created_at: "2026-07-31T12:00:00Z",
    file_name: "nearby.csv",
    sample_hz: 20,
    status: "completed",
  };
  await page.route("**/api/recordings", (route) => route.fulfill({ json: { runs: [record] } }));
  await page.route("**/api/recordings/nearby", (route) => route.fulfill({
    json: { metadata: record, samples: [
      [0, "car_a", "world", 0, 0, 0, 0],
      [0, "car_b", "world", 0, 0, 0, 0],
    ] },
  }));
  await page.goto("/");
  await page.getByRole("button", { name: "数据分析", exact: true }).click();
  await page.getByText("web_mocap", { exact: true }).click();
  await page.getByRole("button", { name: /nearby.csv/ }).click();

  const first = page.getByRole("button", { name: "地图选择 car_a" });
  const second = page.getByRole("button", { name: "地图选择 car_b" });
  await expect(first).toBeVisible();
  await expect(second).toBeVisible();
  await expect.poll(async () => {
    const a = await first.boundingBox();
    const b = await second.boundingBox();
    return Boolean(a && b && (a.y + a.height <= b.y || b.y + b.height <= a.y));
  }).toBe(true);
});
