import React from "react";
import { render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import CandidateModelBanner from "./CandidateModelBanner";
import { CANDIDATE_MODEL_SOURCE } from "../upperBodyModel";

// The banner must never let the combined model read as accepted or as the
// robot's own version: it names the source it was checked against, says the
// model is not accepted, and lists placeholder links only when there are some.

describe("CandidateModelBanner", () => {
  it("is a status that names the checked source and says the model is not accepted", () => {
    render(<CandidateModelBanner placeholderLinks={[]} />);
    const banner = screen.getByRole("status");

    expect(banner).toHaveTextContent("Candidate model, provisional geometry");
    expect(banner).toHaveTextContent(`checked against tag ${CANDIDATE_MODEL_SOURCE.tag}`);
    expect(banner).toHaveTextContent(CANDIDATE_MODEL_SOURCE.commit);
    expect(banner).toHaveTextContent("The robot does not report which commit it runs.");
    expect(banner).toHaveTextContent("This model is not accepted");
  });

  it("shows no placeholder line when there are no placeholder links", () => {
    render(<CandidateModelBanner placeholderLinks={[]} />);
    expect(screen.getByRole("status")).not.toHaveTextContent(/Placeholder positions/);
  });

  it("lists every placeholder link when there are some", () => {
    render(<CandidateModelBanner placeholderLinks={["openarm_left_base_link", "head_link"]} />);
    expect(screen.getByRole("status")).toHaveTextContent(
      "Placeholder positions, pending M-09: openarm_left_base_link, head_link",
    );
  });
});
