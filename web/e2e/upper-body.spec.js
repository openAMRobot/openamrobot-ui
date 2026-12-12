// Route-level check for RC2-U05a, at the two panel resolutions the smoke test
// uses. This is the check the RC2-U05a review asked for at the initial state:
// before any joint sample exists, the page must say so rather than draw a pose
// built from seeded zeros.
const { test, expect } = require("@playwright/test");

test.beforeEach(async ({ context }) => {
  await context.addInitScript(() => {
    window.localStorage.setItem("openamrRuntimeConfig", JSON.stringify({ demoMode: true }));
    // The first-run wizard is a full-screen overlay that swallows clicks. On a
    // robot panel it never appears twice, but a fresh browser profile sees it.
    window.localStorage.setItem("openamrOnboardingSeen", "true");
  });
});

test("Upper Body says there is no pose instead of drawing one", async ({ page }) => {
  await page.goto("/upper-body");

  await expect(page.getByRole("heading", { name: "Upper Body" })).toBeVisible();

  // No joint-state sample in this profile: the panel must state that, and the
  // badge must exist whether or not the model finished loading.
  await expect(page.getByText("Pose unavailable")).toBeVisible();

  // The seeded-zero failure mode: a numeric pose presented as if it were current.
  await expect(page.getByText(/\b0\.0+\s*rad\b/)).toHaveCount(0);
});

test("Operate is off, with the reason on screen", async ({ page }) => {
  await page.goto("/upper-body");

  await page.getByRole("tab", { name: "Operate" }).click();

  await expect(page.getByText("Operate is off")).toBeVisible();
  await expect(page.getByText(/Manipulation API not accepted yet/)).toBeVisible();
  // No operation control is offered while the contract is missing.
  await expect(page.getByRole("button", { name: /run|start|execute/i })).toHaveCount(0);
});
