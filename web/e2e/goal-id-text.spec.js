const { test, expect } = require("@playwright/test");

// #131: rosbridge sends a uint8[] field as base64 text, so goal_id.uuid is a
// string on the wire. Production build and the real roslib, with every socket
// intercepted locally. Never contact a bridge. One handler that throws on the
// status topic also silences the handlers after it; the Jest double cannot
// show that, a browser can.
test("#131 goal id as base64 text: card, question at goal end, waypoint queue", async ({ page }) => {
  const GOAL_A = "NGNPlmXnQka72ROx8Bcc/Q==";
  const GOAL_B = "BwcHBwcHBwcHBwcHBwcHBw==";
  const GOAL_C = "AQIDBAUGBwgJCgsMDQ4PEA==";
  const goals = [];
  const pageErrors = [];
  page.on("pageerror", (error) => pageErrors.push(String(error)));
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
  const status = (code, uuid) =>
    emit("/ui/navigate_to_pose/status", { status_list: [{ status: code, goal_info: { goal_id: { uuid } } }] });
  const heartbeat = setInterval(() => emit("/safety/stop_lock", { data: false }), 50);
  const maps = setInterval(() => emit("/ui/map", grid), 300);
  const canvas = page.locator("#nav_div canvas");
  // A waypoint needs a press and a drag; a short click sets nothing.
  const dragOnMap = async (dx, dy) => {
    const box = await canvas.boundingBox();
    const x = box.x + box.width / 2 + dx;
    const y = box.y + box.height / 2 + dy;
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 25, y, { steps: 5 });
    await page.mouse.up();
  };
  try {
    await page.goto("/");
    await page.waitForFunction(() => window.NAV2D?.mapBounds?.maxX === 2.5);
    const home = page.getByRole("button", { name: /go home/i });
    await expect(home).toBeEnabled();
    await canvas.scrollIntoViewIfNeeded();
    // At 1280 x 800 a toast can lie over the buttons below the map, and a
    // hovered toast does not time out. This test is about goal ids, so toasts
    // are shown but take no pointer events here.
    await page.addStyleTag({
      content: ".Toastify__toast-container, .Toastify__toast-container * { pointer-events: none !important; }",
    });

    // The Navigation card follows a goal whose id is text (started elsewhere).
    status(2, GOAL_A);
    await expect(page.getByText("Navigating", { exact: true })).toBeVisible();
    await expect(page.getByRole("button", { name: "Cancel", exact: true })).toBeVisible();
    emit("/navigate_to_pose/_action/feedback", { goal_id: { uuid: GOAL_A }, feedback: { distance_remaining: 3.2 } });
    await expect(page.getByText(/3\.20\s*m remaining/)).toBeVisible();

    // The question closes by itself when that goal ends, and sends nothing.
    await home.click();
    await expect(page.getByRole("dialog", { name: /Replace the active goal/ })).toBeVisible();
    status(4, GOAL_A);
    await expect(page.getByRole("dialog")).toHaveCount(0);
    await expect(page.getByText("Succeeded", { exact: true })).toBeVisible();
    await page.waitForTimeout(750); // longer than the 500 ms confirmation read
    expect(goals).toHaveLength(0);

    // The waypoint queue goes on to its second waypoint, then ends.
    await page.getByRole("button", { name: /add waypoint/i }).click();
    await dragOnMap(-40, -30);
    await dragOnMap(30, 40);
    await expect(page.getByText(/Waypoint Queue \(2\)/)).toBeVisible();
    await page.getByRole("button", { name: /execute queue/i }).click();
    await expect.poll(() => goals.length).toBe(1);
    status(2, GOAL_B);
    status(4, GOAL_B);
    await expect.poll(() => goals.length).toBe(2);
    expect(goals[1].pose.position).not.toMatchObject(goals[0].pose.position);
    await expect(page.getByRole("button", { name: /stop queue/i })).toBeVisible();
    status(2, GOAL_C);
    status(4, GOAL_C);
    await expect(page.getByRole("button", { name: /stop queue/i })).toHaveCount(0);
    await page.waitForTimeout(750);
    expect(goals).toHaveLength(2);

    expect(pageErrors.filter((text) => /join is not a function/.test(text))).toEqual([]);
  } finally {
    clearInterval(heartbeat);
    clearInterval(maps);
  }
});
