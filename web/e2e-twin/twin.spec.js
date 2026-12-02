// Opt-in UI smoke checks against the headless platform simulation.
const { test, expect } = require("@playwright/test");

const goal = { id: "twin-goal", name: "TwinGoal", x: 1.0, y: 0.0, z: 0.0, w: 1.0 };

async function resumeThroughGate(page) {
  const resume = page.getByRole("button", { name: "Resume", exact: true });
  await expect(resume).toBeVisible({ timeout: 30000 });
  await expect(async () => {
    if (!(await resume.isVisible())) return;
    await expect(resume).toBeEnabled({ timeout: 3000 });
    await resume.click();
    await page.getByRole("button", { name: "Confirm resume", exact: true }).click();
    try {
      await expect(resume).toBeHidden({ timeout: 3000 });
    } catch (error) {
      const refusal = await page.getByText(/^Resume failed:/).textContent({ timeout: 1000 })
        .catch(() => "Resume is still pending");
      console.log(refusal);
      throw error;
    }
  }).toPass({ timeout: 30000, intervals: [1000, 2000, 4000] });
}

test("connects, resumes, cancels and stops navigation on the twin", async ({ page }) => {
  await page.addInitScript((waypoint) => {
    localStorage.setItem("openamrOnboardingSeen", "true");
    localStorage.setItem("openamrRuntimeConfig", JSON.stringify({ demoMode: false }));
    localStorage.setItem("openamrSavedWaypoints", JSON.stringify([waypoint]));
  }, goal);
  await page.goto("/");
  await expect(page.getByText("Robot connected").first()).toBeVisible({ timeout: 60000 });

  await resumeThroughGate(page);

  const waypoint = page.getByRole("button", { name: /^(?:\u25b8 )?TwinGoal$/ });
  await waypoint.click();
  await expect(page.getByText("Navigating", { exact: true })).toBeVisible({ timeout: 30000 });
  const cancel = page.getByRole("button", { name: "Cancel", exact: true });
  await expect(cancel).toBeVisible({ timeout: 30000 });
  await cancel.click();
  const canceled = page.getByText("Canceled", { exact: true }).first();
  await expect(canceled).toBeVisible({ timeout: 30000 });

  await waypoint.click();
  await expect(page.getByText("Navigating", { exact: true })).toBeVisible({ timeout: 30000 });
  await page.getByRole("button", { name: "Stop (software)", exact: true }).first().click();
  await expect(page.getByText(/The platform stop lock is engaged/))
    .toBeVisible({ timeout: 10000 });
  await expect(canceled).toBeVisible({ timeout: 30000 });
  await resumeThroughGate(page);
  await expect(cancel).toBeHidden();
});
