const { test, expect } = require("@playwright/test");
test.beforeEach(async ({ page }) => {
  await page.addInitScript(() => {
    window.__forbiddenCallerCount = 0;
    const forbidden = () => { window.__forbiddenCallerCount++; throw new Error("Fixture must not construct a ROS caller"); };
    window.ROSLIB = { Topic: forbidden, Service: forbidden, ActionClient: forbidden };
  });
  const external = [];
  await page.route("**/*", (route) => {
    if (new URL(route.request().url()).hostname === "127.0.0.1") return route.continue();
    external.push(route.request().url()); return route.abort();
  });
  page.on("websocket", (socket) => external.push(socket.url()));
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(String(err)));
  page.__fixtureExternalRequests = external;
  page.__fixtureErrors = pageErrors;
  await page.goto("/");
});
test.afterEach(async ({ page }) => {
  expect(page.__fixtureExternalRequests).toEqual([]);
  expect(page.__fixtureErrors).toEqual([]);
  expect(await page.evaluate(() => window.__forbiddenCallerCount)).toBe(0);
});
test("missing data and stale data never display readiness or invented zero", async ({ page }, info) => {
  await expect(page.getByRole("note")).toContainText("FIXTURE PREVIEW");
  await expect(page.getByRole("button", { name: "Plan fixture", exact: true })).toBeDisabled();
  await expect(page.getByRole("table")).toContainText("UNKNOWN");
  await page.getByLabel("Fixture scenario").selectOption("ready");
  await page.getByLabel("Fixture scenario").selectOption("stale");
  await expect(page.getByRole("table")).toContainText("STALE");
  await expect(page.getByRole("table")).not.toContainText("0.1 rad");
  await page.screenshot({ path: info.outputPath("stale-telemetry.png"), fullPage: true });
});
test("failed planning blocks execution; preview is separately required", async ({ page }) => {
  await page.getByLabel("Fixture scenario").selectOption("ready");
  await page.getByRole("button", { name: "Plan fixture", exact: true }).click();
  await page.getByRole("button", { name: "Supply failed fixture plan" }).click();
  await expect(page.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
  await page.getByRole("button", { name: "Plan fixture", exact: true }).click();
  await page.getByRole("button", { name: "Supply successful fixture plan" }).click();
  await expect(page.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
});
test("fixture execution keeps terminal outcome distinct and reconnect never retries", async ({ page }, info) => {
  await page.getByLabel("Fixture scenario").selectOption("ready");
  await page.getByRole("button", { name: "Plan fixture", exact: true }).click();
  await page.getByRole("button", { name: "Supply successful fixture plan" }).click();
  await page.getByRole("button", { name: "Preview fixture", exact: true }).click();
  await page.getByRole("button", { name: "Supply fixture preview" }).click();
  await page.getByRole("button", { name: "Execute fixture locally" }).click();
  await page.getByRole("button", { name: "Supply CANCELLED fixture result" }).click();
  await expect(page.getByTestId("operation-state")).toContainText("outcome: CANCELLED");
  await page.getByRole("button", { name: "Simulate disconnect" }).click();
  await page.getByRole("button", { name: "Simulate reconnect" }).click();
  await expect(page.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
  await page.screenshot({ path: info.outputPath("reconnect-no-retry.png"), fullPage: true });
});
