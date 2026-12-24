const { test, expect } = require("@playwright/test");

// Production canvas and real mouse input, with every socket intercepted locally.
// Never contact a bridge. Observe outgoing messages, not just the button state.
test("#128 saved pin stays passive across reload; only its list button sends", async ({ page }) => {
  const goals = [];
  const grid = {
    header: { frame_id: "map" },
    info: {
      width: 50, height: 50, resolution: 0.1,
      origin: { position: { x: -2.5, y: -2.5, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
    },
    data: Array(2500).fill(0),
  };
  await page.addInitScript(() => {
    localStorage.setItem("openamrRuntimeConfig", JSON.stringify({
      demoMode: false, rosbridgeHost: "127.0.0.1", cameraPort: "4173",
    }));
    localStorage.setItem("openamrOnboardingSeen", "true");
  });
  let socket;
  await page.routeWebSocket(/.*/, (ws) => {
    socket = ws;
    ws.onClose(() => { if (socket === ws) socket = null; });
    ws.onMessage((text) => {
      const m = JSON.parse(text);
      if (m.op === "publish" && m.topic === "/goal_pose") goals.push(m.msg);
    });
  });
  const emit = (topic, msg) => socket?.send(JSON.stringify({ op: "publish", topic, msg }));
  const heartbeat = setInterval(() => emit("/safety/stop_lock", { data: false }), 50);
  const maps = setInterval(() => emit("/ui/map", grid), 300);
  const canvas = page.locator("#nav_div canvas");
  const ready = async () => {
    await page.waitForFunction(() => window.NAV2D?.mapBounds?.maxX === 2.5);
    await expect(page.getByRole("button", { name: /go home/i })).toBeEnabled();
    await canvas.scrollIntoViewIfNeeded();
  };
  const clickPin = async () => {
    await page.waitForFunction(() => window.NAV2D.savedWaypointItems.length === 1);
    const point = await canvas.evaluate((el) => {
      const { marker } = window.NAV2D.savedWaypointItems[0];
      if (!marker.visible || !marker.parent || window.NAV2D.arePointsSettable) {
        throw new Error("Expected a rendered pin with Goal mode off");
      }
      // Locate a painted pixel, independent of marker scale (#129).
      const rect = el.getBoundingClientRect();
      for (let x = -12; x <= 12; x++) {
        const p = marker.localToGlobal(x, 0);
        if (marker.hitTest(x, 0) && p.x > 3 && p.x < el.width - 3 && p.y > 3 && p.y < el.height - 3) {
          return { x: p.x * rect.width / el.width, y: p.y * rect.height / el.height };
        }
      }
      throw new Error("No visible pin pixel");
    });
    await canvas.click({ position: point });
    await canvas.click({ position: { x: 35, y: 35 } });
    await page.waitForTimeout(750); // longer than the existing 500 ms confirmation read
    await expect(page.getByRole("dialog")).toHaveCount(0);
    expect.soft(goals).toHaveLength(0);
  };
  try {
    await page.goto("/");
    await ready();
    await canvas.click({ button: "right" });
    await page.getByText("Save waypoint here", { exact: true }).click();
    await page.getByPlaceholder("Waypoint name").fill("Pin128");
    await page.getByPlaceholder("Waypoint name").press("Enter");
    await clickPin();
    await page.reload();
    await ready();
    await clickPin();
    const saved = await page.evaluate(() => JSON.parse(localStorage.getItem("openamrSavedWaypoints"))[0]);
    const button = page.getByRole("button", { name: /▸ Pin128/ });
    await button.click();
    await expect.poll(() => goals.length).toBe(1);
    expect(goals[0].pose.position).toMatchObject({ x: saved.x, y: saved.y });
    emit("/ui/navigate_to_pose/status", { status_list: [{ status: 2, goal_info: { goal_id: { uuid: [1] } } }] });
    await expect(page.getByText("Navigating", { exact: true })).toBeVisible();
    await button.click();
    const dialog = page.getByRole("dialog", { name: /Replace the active goal/ });
    await dialog.getByRole("button", { name: "Cancel" }).click();
    await page.waitForTimeout(750);
    expect(goals).toHaveLength(1);
  } finally {
    clearInterval(heartbeat);
    clearInterval(maps);
  }
});
