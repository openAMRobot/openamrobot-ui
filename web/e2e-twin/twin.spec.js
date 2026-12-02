// Opt-in UI smoke checks against the headless platform simulation.
const { test, expect } = require("@playwright/test");

const goal = { id: "twin-goal", name: "TwinGoal", x: 1.0, y: 0.0, z: 0.0, w: 1.0 };

test("connects, resumes, and cancels a navigation goal on the twin", async ({ page }) => {
  await page.addInitScript((waypoint) => {
    localStorage.setItem("openamrOnboardingSeen", "true");
    localStorage.setItem("openamrRuntimeConfig", JSON.stringify({ demoMode: false }));
    localStorage.setItem("openamrSavedWaypoints", JSON.stringify([waypoint]));
  }, goal);
  await page.goto("/");
  await expect(page.getByText("Robot connected").first()).toBeVisible({ timeout: 60000 });

  const resume = page.getByRole("button", { name: "Resume", exact: true });
  await expect(resume).toBeEnabled({ timeout: 30000 });
  await resume.click();
  await page.getByRole("button", { name: "Confirm resume", exact: true }).click();
  await expect(resume).toBeHidden({ timeout: 30000 });

  await page.getByRole("button", { name: /TwinGoal/ }).click();
  const cancel = page.getByRole("button", { name: "Cancel", exact: true });
  await expect(cancel).toBeVisible({ timeout: 30000 });
  await cancel.click();
  await expect(page.getByText("Canceled", { exact: true }).first())
    .toBeVisible({ timeout: 30000 });
});
