import React from "react";
import { render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import DescriptionModeBanner from "./DescriptionModeBanner";

const renderBanner = (props) =>
  render(
    <DescriptionModeBanner
      mode="live"
      onModeChange={() => {}}
      rosStatus="connected"
      liveConnected
      poseSource={null}
      pathPointCount={0}
      {...props}
    />,
  );

const poseBadge = () =>
  screen.getByText(/^(No pose|Pose: .*)$/).closest(".status-badge");

describe("DescriptionModeBanner pose badge", () => {
  it("reads No pose in a neutral badge without an AMCL pose, and says the model is not at the robot", () => {
    renderBanner({ poseSource: null });
    const badge = poseBadge();
    expect(badge).toHaveTextContent(/^No pose$/);
    expect(badge).toHaveClass("status-badge--neutral");
    expect(badge.closest("span[title]")).toHaveAttribute(
      "title",
      expect.stringMatching(
        /No AMCL pose received on this page yet.*drawn at the origin/,
      ),
    );
    expect(document.body).not.toHaveTextContent(/Estimated|Not localized/);
  });

  it("reads Pose: Map-corrected in a success badge with an AMCL pose", () => {
    renderBanner({ poseSource: "amcl" });
    const badge = poseBadge();
    expect(badge).toHaveTextContent(/^Pose: Map-corrected$/);
    expect(badge).toHaveClass("status-badge--success");
  });

  it("an unexpected source, such as the old odom, is not shown as a pose", () => {
    renderBanner({ poseSource: "odom" });
    const badge = poseBadge();
    expect(badge).toHaveTextContent(/^No pose$/);
    expect(badge).toHaveClass("status-badge--neutral");
  });

  it("says the model follows the map pose only once an AMCL pose arrives", () => {
    renderBanner();
    expect(screen.getByText(/Once an AMCL pose arrives/)).toBeInTheDocument();
  });

  it("shows no pose badge in Description Mode", () => {
    renderBanner({ mode: "description" });
    expect(screen.queryByText(/^(No pose|Pose: .*)$/)).toBeNull();
  });
});
