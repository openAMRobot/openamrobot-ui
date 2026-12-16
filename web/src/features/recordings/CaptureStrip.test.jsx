import React from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { MemoryRouter } from "react-router-dom";

import CaptureStrip from "./CaptureStrip";
import * as api from "./recordingsApi";

jest.mock("./recordingsApi");

const TOPICS = ["/head/image", "/wrist/image"];
const fresh = (id, at = 1000) => ({ id, label: id, receivedAtMs: at, staleAfterMs: 500 });
const STREAMS = [fresh("head"), fresh("wrist")];

const flush = () => act(async () => { await Promise.resolve(); await Promise.resolve(); });

const mount = (props = {}) =>
  render(
    <MemoryRouter>
      <CaptureStrip streams={STREAMS} topics={TOPICS} now={() => 1200} pollMs={2000} {...props} />
    </MemoryRouter>,
  );

const type = (value) => fireEvent.change(screen.getByTestId("capture-label"), { target: { value } });

beforeEach(() => {
  jest.useFakeTimers();
  api.fetchRecordingsStatus.mockResolvedValue({ recording: null, replay: null });
  api.startRecording.mockResolvedValue({ id: "r1" });
  api.stopRecording.mockResolvedValue({});
});
afterEach(() => {
  jest.useRealTimers();
  jest.resetAllMocks();
});

describe("CaptureStrip", () => {
  it("starts nothing by itself: no start call on mount, poll or reconnect", async () => {
    mount();
    await flush();
    act(() => jest.advanceTimersByTime(10000));
    await flush();
    expect(api.startRecording).not.toHaveBeenCalled();
    expect(api.stopRecording).not.toHaveBeenCalled();
  });

  it("Record sends the label and the explicit topic list, never all topics", async () => {
    mount();
    await flush();
    type("Episode 7");
    expect(screen.getByTestId("capture-record").disabled).toBe(false);
    fireEvent.click(screen.getByTestId("capture-record"));
    await flush();
    expect(api.startRecording).toHaveBeenCalledTimes(1);
    expect(api.startRecording).toHaveBeenCalledWith({
      name: "Episode 7",
      description: "Episode: Episode 7",
      topics: TOPICS,
    });
  });

  it("Record stays off with a stale stream and says why", async () => {
    mount({ now: () => 5000 });
    await flush();
    type("Episode 7");
    expect(screen.getByTestId("capture-record").disabled).toBe(true);
    expect(screen.getByTestId("capture-blockers").textContent).toMatch(/not fresh/);
    fireEvent.click(screen.getByTestId("capture-record"));
    expect(api.startRecording).not.toHaveBeenCalled();
  });

  it("with no health input every stream is unknown and Record is off", async () => {
    mount({ streams: [] });
    await flush();
    type("Episode 7");
    expect(screen.getByTestId("capture-streams").textContent).toMatch(/No streams configured/);
    expect(screen.getByTestId("capture-record").disabled).toBe(true);
  });

  it("shows Unknown when the status request fails, and Record stays off", async () => {
    api.fetchRecordingsStatus.mockRejectedValue(new Error("down"));
    mount();
    await flush();
    type("Episode 7");
    expect(screen.getByTestId("capture-state").textContent).toMatch(/unknown/i);
    expect(screen.getByTestId("capture-record").disabled).toBe(true);
  });

  it("a recording in progress: shows it, Stop works even with stale streams", async () => {
    api.fetchRecordingsStatus.mockResolvedValue({ recording: { id: "r1", name: "Episode 7" }, replay: null });
    mount({ now: () => 99999 });
    await flush();
    expect(screen.getByTestId("capture-state").textContent).toMatch(/Recording: Episode 7/);
    expect(screen.getByTestId("capture-record").disabled).toBe(true);
    expect(screen.getByTestId("capture-stop").disabled).toBe(false);
    fireEvent.click(screen.getByTestId("capture-stop"));
    await flush();
    expect(api.stopRecording).toHaveBeenCalledTimes(1);
  });

  it("shows a failed start and does not claim it recorded", async () => {
    api.startRecording.mockRejectedValue(new Error("A recording is already in progress"));
    mount();
    await flush();
    type("Episode 7");
    fireEvent.click(screen.getByTestId("capture-record"));
    await flush();
    expect(screen.getByTestId("capture-error").textContent).toMatch(/already in progress/);
    expect(screen.getByTestId("capture-state").textContent).toMatch(/Not recording/);
  });

  it("links to Recordings and renders no other link or hidden command", async () => {
    mount();
    await flush();
    expect(screen.getByTestId("capture-link").getAttribute("href")).toBe("/recordings");
    expect(screen.getAllByRole("button")).toHaveLength(2);
  });
});
