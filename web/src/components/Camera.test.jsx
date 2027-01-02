import React from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";
import Camera, { NO_IMAGE_AFTER_MS } from "./Camera";
import { CAMERA_TOPIC_OPTIONS } from "../shared/constants";

let mockConfig;
jest.mock("../app/App", () => ({
  useRuntimeConfig: () => ({ config: mockConfig }),
}));
jest.mock("../shared/constants/runtimeConfig", () => ({
  resolveRosbridgeHost: (config) => config.rosbridgeHost,
}));

const start = () => fireEvent.click(screen.getByRole("button", { name: "Start camera" }));
const image = () => screen.getByRole("img", { name: "Camera feed" });

beforeEach(() => {
  mockConfig = { rosbridgeHost: "robot-a.invalid", cameraPort: "8080" };
});

it("starts paused, opens the existing HTTP viewer and releases it on Stop", () => {
  render(<Camera />);
  expect(screen.queryByRole("img")).not.toBeInTheDocument();
  expect(screen.getByText("Camera paused")).toBeInTheDocument();
  start();
  const url = new URL(image().src);
  expect(url.hostname).toBe("robot-a.invalid");
  expect(url.port).toBe("8080");
  expect(url.pathname).toBe("/stream");
  expect(url.searchParams.get("type")).toBe("mjpeg");
  expect(url.searchParams.get("topic")).toBeTruthy();
  fireEvent.load(image());
  expect(screen.getByText("Image received")).toBeInTheDocument();
  expect(screen.getByText(/freshness are unknown/)).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Stop" }));
  expect(screen.queryByRole("img")).not.toBeInTheDocument();
});

it.each(["rosbridgeHost", "cameraPort"])("clears the old stream when %s changes", (key) => {
  const { rerender } = render(<Camera />);
  start();
  fireEvent.load(image());
  mockConfig = { ...mockConfig, [key]: key === "cameraPort" ? "8081" : "robot-b.invalid" };
  rerender(<Camera />);
  expect(screen.queryByRole("img")).not.toBeInTheDocument();
  expect(screen.getByText("Camera paused")).toBeInTheDocument();
  start();
  expect(new URL(image().src)[key === "cameraPort" ? "port" : "hostname"])
    .toBe(mockConfig[key]);
});

it("keeps the stream when unrelated settings change", () => {
  const { rerender } = render(<Camera />);
  start();
  const oldImage = image();
  mockConfig = { ...mockConfig, notificationsEnabled: true };
  rerender(<Camera />);
  expect(image()).toBe(oldImage);
});

it("requires a fresh Start after a source or quality change", () => {
  render(<Camera />);
  start();
  const source = screen.getByLabelText("Camera source");
  const other = [...source.options].find((o) => o.value !== source.value && !o.disabled);
  expect(other).toBeDefined();
  fireEvent.change(source, { target: { value: other.value } });
  expect(screen.queryByRole("img")).not.toBeInTheDocument();
  start();
  expect(new URL(image().src).searchParams.get("topic")).toBe(other.value);
  fireEvent.change(screen.getByLabelText("Camera quality"), { target: { value: "low" } });
  expect(screen.queryByRole("img")).not.toBeInTheDocument();
  start();
  expect(new URL(image().src).searchParams.get("width")).toBe("320");
});

it("retries an unavailable stream using a new image element", () => {
  render(<Camera />);
  start();
  const previous = image();
  fireEvent.error(previous);
  fireEvent.click(screen.getByRole("button", { name: "Camera unavailable" }));
  expect(image()).not.toBe(previous);
  expect(image()).not.toHaveStyle({ display: "none" });
  fireEvent.load(image());
  expect(screen.getByText("Image received")).toBeInTheDocument();
});

it("opens fullscreen only for an active stream", () => {
  const open = jest.spyOn(window, "open").mockImplementation(() => null);
  render(<Camera />);
  expect(screen.getByRole("button", { name: "Full" })).toBeDisabled();
  start();
  fireEvent.click(screen.getByRole("button", { name: "Full" }));
  expect(open).toHaveBeenCalledWith(image().src, "_blank", "noopener,noreferrer");
  open.mockRestore();
});

it("shows the selected topic without inventing camera identity, frame or calibration", () => {
  render(<Camera />);
  const details = screen.getByText("Camera source and metadata").closest("details");
  fireEvent.click(screen.getByText("Camera source and metadata"));
  const source = screen.getByLabelText("Camera source");
  const readout = () => details.querySelector("dl").textContent;
  expect(readout()).toContain(source.value);
  // The dropdown is a choice, not a report that the source is running (#110).
  expect(readout()).toContain(`Selected stream${source.selectedOptions[0].label}`);
  expect(readout()).not.toContain("Configured stream");
  expect(readout()).toContain("Physical camera identityNot reported");
  expect(readout()).toContain("Capture timestampNot reported");
  expect(readout()).toContain("Coordinate frameNot reported");
  expect(readout()).toContain("Calibration IDNot reported");
  const other = [...source.options].find((option) => option.value !== source.value && !option.disabled);
  fireEvent.change(source, { target: { value: other.value } });
  expect(readout()).toContain(other.value);
  expect(readout()).toContain(other.label);
  expect(screen.getByText(/No perception target is available/)).toBeInTheDocument();
});

it("does not construct ROS callers during view, retry, Stop or unmount", () => {
  const Topic = jest.fn(), Service = jest.fn(), ActionClient = jest.fn();
  const previous = window.ROSLIB;
  window.ROSLIB = { Topic, Service, ActionClient };
  try {
    const { unmount } = render(<Camera />);
    start();
    fireEvent.error(image());
    fireEvent.click(screen.getByRole("button", { name: "Camera unavailable" }));
    fireEvent.click(screen.getByRole("button", { name: "Stop" }));
    unmount();
    for (const caller of [Topic, Service, ActionClient]) expect(caller).not.toHaveBeenCalled();
  } finally {
    window.ROSLIB = previous;
  }
});

it.each(CAMERA_TOPIC_OPTIONS.map(({value})=>value))("keeps %s raw in the image src for web_video_server",(topic)=>{
 render(<Camera />);
 fireEvent.change(screen.getByLabelText("Camera source"),{target:{value:topic}});
 start();
 expect(image().getAttribute("src")).toBe(`http://robot-a.invalid:8080/stream?topic=${topic}&type=mjpeg&quality=45&width=480&height=360`);
 expect(image().getAttribute("src")).not.toContain("%2F");
});

describe("no image from the selected stream (#110)", () => {
  beforeEach(() => jest.useFakeTimers());
  afterEach(() => jest.useRealTimers());

  const wait = (ms) => act(() => jest.advanceTimersByTime(ms));
  const source = () => screen.getByLabelText("Camera source");
  const label = () => source().selectedOptions[0].label;

  it("says no image came from the selected stream when no frame arrives", () => {
    render(<Camera />);
    start();
    wait(NO_IMAGE_AFTER_MS - 1);
    expect(screen.getByText("Connecting to camera")).toBeInTheDocument();
    wait(1);
    expect(screen.getByText("No image received")).toBeInTheDocument();
    expect(screen.queryByText("Connecting to camera")).not.toBeInTheDocument();
    expect(
      screen.getByText(`No image from ${label()}. The camera may be off, or nothing publishes ${source().value}.`),
    ).toBeInTheDocument();
    expect(screen.queryByText("Image received")).not.toBeInTheDocument();
  });

  it("shows a frame that arrives late", () => {
    render(<Camera />);
    start();
    wait(NO_IMAGE_AFTER_MS);
    expect(screen.getByText("No image received")).toBeInTheDocument();
    fireEvent.load(image());
    expect(screen.getByText("Image received")).toBeInTheDocument();
    expect(screen.queryByText(/^No image from/)).not.toBeInTheDocument();
  });

  it("never reports no image for a stream whose first frame arrived", () => {
    render(<Camera />);
    start();
    fireEvent.load(image());
    wait(NO_IMAGE_AFTER_MS * 2);
    expect(screen.getByText("Image received")).toBeInTheDocument();
    expect(screen.queryByText("No image received")).not.toBeInTheDocument();
  });

  it("times each Start on its own: an earlier stream's wait does not end the new one", () => {
    render(<Camera />);
    start();
    wait(NO_IMAGE_AFTER_MS - 1000);
    const other = [...source().options].find((o) => o.value !== source().value);
    fireEvent.change(source(), { target: { value: other.value } });
    start();
    wait(NO_IMAGE_AFTER_MS - 1);
    expect(screen.getByText("Connecting to camera")).toBeInTheDocument();
    wait(1);
    expect(screen.getByText(`No image from ${other.label}. The camera may be off, or nothing publishes ${other.value}.`)).toBeInTheDocument();
  });

  it("stays paused after Stop: no message about an image nobody asked for", () => {
    render(<Camera />);
    start();
    fireEvent.click(screen.getByRole("button", { name: "Stop" }));
    wait(NO_IMAGE_AFTER_MS * 2);
    expect(screen.getByText("Camera paused")).toBeInTheDocument();
    expect(screen.queryByText("No image received")).not.toBeInTheDocument();
  });
});
