// Browser checks of the existing viewer with an intercepted synthetic image.
// This is not ROS, MJPEG frame-freshness or real-camera acceptance.
const { test, expect } = require("@playwright/test");
const PNG = Buffer.from("iVBORw0KGgoAAAANSUhEUgAAAAIAAAACCAIAAAD91JpzAAAAEklEQVR4nGNwaDjg0HCAAUIBACgOBgGSj3AdAAAAAElFTkSuQmCC", "base64");

test.beforeEach(async ({ context }) => {
  await context.addInitScript(() => {
    localStorage.setItem("openamrRuntimeConfig", JSON.stringify({
      demoMode: true, rosbridgeHost: "camera-fixture.invalid", cameraPort: "8080",
    }));
  });
});

test("camera renders an image, reports unknown freshness and releases it", async ({ page }, testInfo) => {
  const requests = [];
  await page.route("http://camera-fixture.invalid:8080/stream?**", async (route) => {
    requests.push(route.request().url());
    const rawQuery = route.request().url().split("?")[1];
    const rawTopic = rawQuery.split("&").find((part) => part.startsWith("topic=")).slice(6);
    await route.fulfill(rawTopic === "/rgb_image"
      ? { contentType: "image/png", body: PNG }
      : { status: 404, body: "Unknown raw topic" });
  });
  await page.goto("/info");
  await page.getByRole("button", { name: "Skip", exact: true }).click();
  const camera = page.getByRole("region", { name: "Camera viewer" });
  await expect(camera.getByText("Camera paused", { exact: true })).toBeVisible();
  await camera.getByRole("button", { name: "Start camera", exact: true }).click();
  await expect(camera.getByText("Image received", { exact: true })).toBeVisible();
  await expect(camera.getByText(/Capture time and freshness are unknown/)).toBeVisible();
  expect(requests).toHaveLength(1);
  await expect(camera.getByRole("img", {name: "Camera feed"})).toHaveAttribute("src", /[?&]topic=\/rgb_image(?:&|$)/);
  expect(requests[0]).not.toContain("%2F");
  expect(new URL(requests[0]).searchParams.get("type")).toBe("mjpeg");
  await camera.getByText("Camera source and metadata", { exact: true }).click();
  await expect(camera.locator("details")).toContainText("Calibration ID");
  await expect(camera.locator("details")).toContainText("Not reported");
  await expect(camera.locator("details")).toContainText(new URL(requests[0]).searchParams.get("topic"));
  const screenshot = testInfo.outputPath("camera-view.png");
  await page.screenshot({ path: screenshot });
  await testInfo.attach("camera-view", { path: screenshot, contentType: "image/png" });
  await camera.getByLabel("Camera quality").selectOption("low");
  await expect(camera.getByRole("img", { name: "Camera feed" })).toHaveCount(0);
  await camera.getByRole("button", { name: "Start camera", exact: true }).click();
  await expect(camera.getByText("Image received", { exact: true })).toBeVisible();
  expect(new URL(requests[1]).searchParams.get("width")).toBe("320");
  await camera.getByRole("button", { name: "Stop", exact: true }).click();
  await expect(camera.getByRole("img", { name: "Camera feed" })).toHaveCount(0);
});

test("camera reports an image failure and can retry", async ({ page }) => {
  let attempts = 0;
  await page.route("http://camera-fixture.invalid:8080/stream?**", async (route) => {
    attempts += 1;
    await route.fulfill(attempts === 1
      ? { status: 404, body: "missing fixture" }
      : { contentType: "image/png", body: PNG });
  });
  await page.goto("/info");
  await page.getByRole("button", { name: "Skip", exact: true }).click();
  const camera = page.getByRole("region", { name: "Camera viewer" });
  await camera.getByRole("button", { name: "Start camera", exact: true }).click();
  await expect(camera.getByRole("button", { name: "Camera unavailable" })).toBeVisible();
  await camera.getByRole("button", { name: "Camera unavailable" }).click();
  await expect(camera.getByText("Image received", { exact: true })).toBeVisible();
  expect(attempts).toBe(2);
});

// #110: a stream request that stays open without a frame (left pending here)
// fires neither load nor error, so only the viewer's own wait can say that no
// image came.
test("camera says no image came from a stream that never sends a frame", async ({ page }) => {
  await page.route("http://camera-fixture.invalid:8080/stream?**", () => {});
  await page.goto("/info");
  await page.getByRole("button", { name: "Skip", exact: true }).click();
  const camera = page.getByRole("region", { name: "Camera viewer" });
  await camera.getByRole("button", { name: "Start camera", exact: true }).click();
  await expect(camera.getByText("Connecting to camera", { exact: true })).toBeVisible();
  await expect(camera.getByText("No image received", { exact: true })).toBeVisible({ timeout: 10000 });
  await expect(camera.getByText(
    "No image from RGB Sim. The camera may be off, or nothing publishes /rgb_image.",
  )).toBeVisible();
  await expect(camera.getByRole("button", { name: "Camera unavailable" })).toHaveCount(0);
});
