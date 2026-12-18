import React from "react";
import { render, screen, within } from "@testing-library/react";
import "@testing-library/jest-dom";

import UpperBodyPanel from "./UpperBodyPanel";
import { JOINT_GROUPS, LIFT_JOINT } from "../upperBodyModel";
import { createFreshnessTracker, readJointState } from "../jointGroupFreshness";

// The panel shows only what /joint_states reported. A group's freshness label
// names missing, invalid and stale joints; a joint without a finite value reads
// "not reported" or "invalid", never a number. Freshness comes from the real
// tracker with fake timestamps, so renaming a state breaks these tests.

const LEFT_ARM = JOINT_GROUPS.find((g) => g.id === "leftArm").joints;
const [LEFT_J1, , , , , , LEFT_J7] = LEFT_ARM;

// Feeds fake JointState messages the way useUpperBodyJointStates does: the
// tracker records them, and positions keep finite values and drop a joint
// whose position turns invalid.
const createFeed = () => {
  const tracker = createFreshnessTracker(JOINT_GROUPS);
  const positions = {};
  return {
    positions,
    send(names, values, ms) {
      const { valid, invalid } = readJointState({ name: names, position: values });
      tracker.record({ valid, invalid }, ms);
      Object.assign(positions, valid);
      invalid.forEach((name) => delete positions[name]);
    },
    sendEvery(names, values, fromMs, toMs, stepMs = 100) {
      for (let ms = fromMs; ms <= toMs; ms += stepMs) this.send(names, values, ms);
    },
    freshness(nowMs) {
      return Object.fromEntries(JOINT_GROUPS.map((g) => [g.id, tracker.status(g.id, nowMs)]));
    },
  };
};

const valuesFor = (names, value = 0.5) => names.map(() => value);

const renderPanel = (feed, nowMs, props = {}) =>
  render(<UpperBodyPanel positions={feed.positions} freshness={feed.freshness(nowMs)} {...props} />);

const group = (id) => screen.getByTestId(`joint-group-${id}`);
const jointRow = (groupId, joint) =>
  within(group(groupId))
    .getAllByRole("listitem")
    .find((row) => row.textContent.startsWith(joint));

describe("UpperBodyPanel", () => {
  it("reads not reported everywhere before any message, with no number", () => {
    renderPanel(createFeed(), 0);

    JOINT_GROUPS.forEach(({ id, joints }) => {
      expect(within(group(id)).getByText("Not reported")).toBeInTheDocument();
      joints.forEach((joint) => expect(jointRow(id, joint)).toHaveTextContent(/not reported$/));
    });
    expect(screen.getByTestId("upper-body-panel").textContent).not.toMatch(/\d\.\d{3}/);
  });

  it("is measuring before a publish rate exists", () => {
    const feed = createFeed();
    feed.send([LIFT_JOINT], [0.2], 0);
    feed.send([LIFT_JOINT], [0.2], 100);
    renderPanel(feed, 150);

    expect(within(group("lift")).getByText("Measuring publish rate")).toBeInTheDocument();
    expect(within(group("leftArm")).getByText("Not reported")).toBeInTheDocument();
  });

  it("shows reported values and the measured period when every joint of a group is fresh", () => {
    const feed = createFeed();
    feed.sendEvery(LEFT_ARM, valuesFor(LEFT_ARM, 0.25), 0, 300);
    renderPanel(feed, 350);

    expect(within(group("leftArm")).getByText("Updating, measured period 100 ms")).toBeInTheDocument();
    LEFT_ARM.forEach((joint) => expect(jointRow("leftArm", joint)).toHaveTextContent(/0\.250$/));
    // One fresh group does not make another look updated.
    expect(within(group("rightArm")).getByText("Not reported")).toBeInTheDocument();
  });

  it("is partial and names a joint that never reported", () => {
    const feed = createFeed();
    const six = LEFT_ARM.slice(0, 6);
    feed.sendEvery(six, valuesFor(six), 0, 300);
    renderPanel(feed, 350);

    expect(within(group("leftArm")).getByText(`Partial (not reported: ${LEFT_J7})`)).toBeInTheDocument();
    expect(jointRow("leftArm", LEFT_J7)).toHaveTextContent(/not reported$/);
    expect(jointRow("leftArm", LEFT_J1)).toHaveTextContent(/0\.500$/);
  });

  it("is partial and shows invalid, not a number, for a non-finite position", () => {
    const feed = createFeed();
    feed.sendEvery(LEFT_ARM, valuesFor(LEFT_ARM), 0, 300);
    feed.send(LEFT_ARM, [NaN, ...valuesFor(LEFT_ARM.slice(1))], 400);
    renderPanel(feed, 450);

    expect(within(group("leftArm")).getByText(`Partial (invalid: ${LEFT_J1})`)).toBeInTheDocument();
    expect(jointRow("leftArm", LEFT_J1)).toHaveTextContent(/invalid$/);
    expect(screen.getByTestId("upper-body-panel").textContent).not.toMatch(/NaN/);
  });

  it("is partial and names a joint that went stale while the others kept reporting", () => {
    const feed = createFeed();
    feed.sendEvery(LEFT_ARM, valuesFor(LEFT_ARM), 0, 300);
    const others = LEFT_ARM.slice(1);
    feed.sendEvery(others, valuesFor(others), 400, 1000);
    renderPanel(feed, 1050);

    expect(within(group("leftArm")).getByText(`Partial (stale: ${LEFT_J1})`)).toBeInTheDocument();
  });

  it("says stale, with the age, when a whole group stops reporting", () => {
    const feed = createFeed();
    feed.sendEvery(LEFT_ARM, valuesFor(LEFT_ARM), 0, 300);
    renderPanel(feed, 1500);

    expect(
      within(group("leftArm")).getByText(`Stale: no update for 1.2 s (stale: ${LEFT_ARM.join(", ")})`),
    ).toBeInTheDocument();
  });

  describe("freshness tone: neutral or warning, never a green OK", () => {
    // One feed at 1050 ms puts every group in a different state.
    const gripper = (side) => JOINT_GROUPS.find((g) => g.id === `${side}Gripper`).joints;
    const allStatesFeed = () => {
      const feed = createFeed();
      feed.sendEvery(LEFT_ARM, valuesFor(LEFT_ARM), 0, 1000); // updating
      feed.send([LIFT_JOINT], [0.2], 1000); // measuring: one interval only
      feed.send([LIFT_JOINT], [0.2], 1040);
      feed.sendEvery([gripper("left")[0]], [0.01], 0, 1000); // partial: second finger missing
      feed.sendEvery(gripper("right"), valuesFor(gripper("right"), 0.01), 0, 300); // stale
      return feed; // rightArm: not reported
    };

    it.each([
      ["leftArm", /^Updating/, "text-themeBlue"],
      ["lift", /^Measuring publish rate$/, "text-themeTextGray"],
      ["leftGripper", /^Partial/, "text-statusYellow"],
      ["rightGripper", /^Stale/, "text-statusYellow"],
      ["rightArm", /^Not reported$/, "text-themeTextGray"],
    ])("%s reads %s in %s", (groupId, text, tone) => {
      renderPanel(allStatesFeed(), 1050);

      const label = within(group(groupId)).getByText(text);
      expect(label).toHaveClass(tone);
      expect(label.className).not.toMatch(/green/i);
    });
  });

  it("reads Unknown, not Updating and with no period, for a state the label does not know", () => {
    // A renamed or new tracker state must never render as the healthy case.
    render(<UpperBodyPanel positions={{}} freshness={{ leftArm: { state: "renamed_state", periodMs: 100 } }} />);

    const label = within(group("leftArm")).getByText("Unknown");
    expect(label).toHaveClass("text-themeTextGray");
    expect(within(group("leftArm")).queryByText(/Updating/)).toBeNull();
    expect(label.textContent).not.toMatch(/ms/);
  });

  it("reads Updating without a period when the period is not a number", () => {
    render(<UpperBodyPanel positions={{}} freshness={{ leftArm: { state: "updating", periodMs: null } }} />);

    expect(within(group("leftArm")).getByText(/^Updating$/)).toHaveClass("text-themeBlue");
  });

  it("states that provenance is not reported and the configuration is unknown by default", () => {
    renderPanel(createFeed(), 0);

    const provenance = screen.getByTestId("model-provenance-availability");
    expect(within(provenance).getAllByText("Not reported")).toHaveLength(3);
    expect(screen.getByTestId("configuration-identity")).toHaveTextContent("model or configuration unknown");
  });

  describe("configuration identity", () => {
    const FULL = {
      column: "c1",
      base_plate: "bp2",
      head_pitch: "hp30",
      base_tilt: "bt0",
      datums_revision: "d7",
    };

    it("shows every field exactly as reported", () => {
      renderPanel(createFeed(), 0, { reportedConfiguration: FULL });
      const identity = screen.getByTestId("configuration-identity");
      Object.values(FULL).forEach((value) => expect(within(identity).getByText(value)).toBeInTheDocument());
      expect(identity).not.toHaveTextContent("model or configuration unknown");
    });

    it("is unknown when any field is missing, never filled in", () => {
      const { datums_revision, ...incomplete } = FULL;
      renderPanel(createFeed(), 0, { reportedConfiguration: incomplete });
      const identity = screen.getByTestId("configuration-identity");
      expect(identity).toHaveTextContent("model or configuration unknown");
      expect(within(identity).queryByText("c1")).toBeNull();
    });

    it("flags the stale hp25 head pitch instead of correcting it", () => {
      renderPanel(createFeed(), 0, { reportedConfiguration: { ...FULL, head_pitch: "hp25" } });
      const identity = screen.getByTestId("configuration-identity");
      expect(within(identity).getByText("hp25")).toBeInTheDocument();
      expect(identity).toHaveTextContent("The robot reports head_pitch hp25");
    });
  });
});
