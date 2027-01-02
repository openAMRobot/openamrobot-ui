import React, { useEffect, useCallback, useRef, useState } from "react";
import {
  CAMERA_TOPIC_OPTIONS,
  DEFAULT_CAMERA_TOPIC,
} from "../shared/constants/index";
import { resolveRosbridgeHost } from "../shared/constants/runtimeConfig";
import { useRuntimeConfig } from "../app/App";
import { EmptyState, LoadingSkeleton } from "../shared/ui/Dashboard";

// No first frame this long after Start: say that no image came from the
// selected stream (#110). The page has no report of which topics publish, and
// an MJPEG request that stays open without a frame fires neither load nor
// error, so only this wait can tell the operator.
export const NO_IMAGE_AFTER_MS = 5000;

const STREAM_PROFILES = {
  low: { quality: 25, width: 320, height: 240 },
  balanced: { quality: 45, width: 480, height: 360 },
  high: { quality: 70, width: 640, height: 480 },
};

const Camera = () => {
  const { config } = useRuntimeConfig();
  const [stream, setStream] = useState(null);
  const generation = useRef(0);
  const videoSrc = stream?.url || "";
  const [topic, setTopic] = useState(DEFAULT_CAMERA_TOPIC);
  const [quality, setQuality] = useState("balanced");
  const [status, setStatus] = useState("idle");

  const host = resolveRosbridgeHost(config);
  const port = config.cameraPort;
  const selectedSource = CAMERA_TOPIC_OPTIONS.find((option) => option.value === topic);

  const stopCamera = useCallback(() => {
    generation.current += 1;
    setStream(null);
    setStatus("idle");
  }, []);

  useEffect(() => {
    stopCamera();
    return () => { generation.current += 1; };
  }, [host, port, stopCamera]);

  const tryToConnectToCamera = useCallback(() => {
    const profile = STREAM_PROFILES[quality] || STREAM_PROFILES.balanced;
    const query = new URLSearchParams({ type: "mjpeg", ...profile });
    // The fixed topic choices contain only ROS name characters. Keep them raw:
    // web_video_server's query parser does not URL-decode topic values.
    const videoSrcString = `http://${host}:${port}/stream?topic=${topic}&${query}`;
    const id = ++generation.current;
    setStatus("loading");
    setStream({ url: videoSrcString, id });
  }, [quality, topic, host, port]);

  useEffect(() => {
    stopCamera();
  }, [quality, topic, stopCamera]);

  // A new stream, a first frame, an error or Stop changes status or stream, and
  // the cleanup clears the timer, so it can only fire for the current wait.
  useEffect(() => {
    if (status !== "loading" || !stream) return undefined;
    const timer = setTimeout(() => setStatus("no-image"), NO_IMAGE_AFTER_MS);
    return () => clearTimeout(timer);
  }, [status, stream]);

  const openFullscreen = () => {
    if (videoSrc) window.open(videoSrc, "_blank", "noopener,noreferrer");
  };

  return (
    <div role="region" aria-label="Camera viewer" className="dashboard-card dashboard-card--recessed flex h-full w-full flex-col overflow-hidden font-[RobotoMono]">
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-borderSubtle bg-bgSurface/70 px-3 py-2">
        <div className="flex items-center gap-2">
          <span
            className={`h-2 w-2 rounded-full ${
              status === "displayed"
                ? "bg-themeBlue"
                : status === "error"
                ? "bg-statusRed"
                : status === "no-image"
                ? "bg-themeTextGray"
                : "bg-statusYellow"
            }`}
          />
          <span className="text-xs uppercase tracking-wider text-themeTextGray">
            Camera
          </span>
        </div>
        <div className="flex flex-wrap items-center justify-end gap-1.5">
          <select
            aria-label="Camera source"
            value={topic}
            onChange={(e) => setTopic(e.target.value)}
            className="rounded border border-borderSubtle bg-bgCard px-2 py-0.5 text-xs text-textWhiteHover"
          >
            {CAMERA_TOPIC_OPTIONS.map(({ value, label }) => (
              <option key={value} value={value}>
                {label}
              </option>
            ))}
          </select>
          <select
            aria-label="Camera quality"
            value={quality}
            onChange={(e) => setQuality(e.target.value)}
            className="rounded border border-borderSubtle bg-bgCard px-2 py-0.5 text-xs text-textWhiteHover"
          >
            <option value="low">Low</option>
            <option value="balanced">Balanced</option>
            <option value="high">High</option>
          </select>
          <button
            type="button"
            onClick={status === "idle" ? tryToConnectToCamera : stopCamera}
            className="min-h-[32px] rounded-lg border border-borderSubtle px-2.5 text-xs text-themeBlue hover:border-themeBlue"
          >
            {status === "idle" ? "Start" : "Stop"}
          </button>
          <button
            type="button"
            onClick={openFullscreen}
            disabled={!videoSrc}
            className="min-h-[32px] rounded-lg border border-borderSubtle px-2.5 text-xs text-themeBlue hover:border-themeBlue disabled:opacity-40"
          >
            Full
          </button>
        </div>
      </div>
      <div className="relative flex min-h-0 flex-1 items-center justify-center bg-bgSurface/30">
        {videoSrc ? (
          <img
            key={stream.id}
            src={videoSrc}
            className="h-full w-full object-cover"
            alt="Camera feed"
            onLoad={() => {
              if (generation.current === stream.id) setStatus("displayed");
            }}
            onError={(e) => {
              if (generation.current !== stream.id) return;
              setStatus("error");
              e.currentTarget.style.display = "none";
            }}
          />
        ) : (
          <EmptyState
            title="Camera is paused"
            description="Start the video feed to see what the robot sees."
            icon={
              <svg
                viewBox="0 0 24 24"
                fill="none"
                stroke="currentColor"
                strokeWidth="1.7"
                className="h-5 w-5"
                aria-hidden="true"
              >
                <rect x="3" y="6" width="14" height="12" rx="3" />
                <path d="m17 10 4-2v8l-4-2" strokeLinejoin="round" />
              </svg>
            }
            action={
              <button
                type="button"
                onClick={tryToConnectToCamera}
                className="rounded-lg border border-themeBlue/40 bg-themeBlue/10 px-4 py-2 text-xs font-semibold text-themeBlue hover:bg-themeBlue hover:text-white"
              >
                Start camera
              </button>
            }
          />
        )}
        {status === "loading" ? (
          <div className="absolute inset-x-8 bottom-8 rounded-xl border border-borderSubtle bg-bgCard/90 p-4 backdrop-blur">
            <LoadingSkeleton lines={2} />
          </div>
        ) : null}
        {status === "no-image" && (
          <div className="absolute inset-x-8 bottom-8 rounded-xl border border-borderSubtle bg-bgCard/90 p-3 text-center text-xs text-themeTextGray backdrop-blur">
            No image from {selectedSource?.label || topic}. The camera may be off,
            or nothing publishes {topic}.
          </div>
        )}
        {status === "error" && (
          <button
            type="button"
            onClick={tryToConnectToCamera}
            className="absolute rounded-lg border border-borderSubtle bg-bgCard px-3 py-2 text-xs text-statusRed"
          >
            Camera unavailable
          </button>
        )}
      </div>
      <div className="border-t border-borderSubtle px-3 py-2 text-xs text-themeTextGray">
        <p role="status" aria-live="polite">
          {status === "idle"
            ? "Camera paused"
            : status === "loading"
            ? "Connecting to camera"
            : status === "no-image"
            ? "No image received"
            : status === "error"
            ? "Camera unavailable"
            : "Image received"}
        </p>
        <p>Read-only image stream. Capture time and freshness are unknown; image display does not indicate robot readiness.</p>
        <details className="mt-2">
          <summary className="cursor-pointer">Camera source and metadata</summary>
          <dl className="mt-1 grid grid-cols-[auto_minmax(0,1fr)] gap-x-3 gap-y-1 break-words">
            <dt>Selected stream</dt><dd>{selectedSource?.label || "Unknown stream"}</dd>
            <dt>Image topic</dt><dd>{topic}</dd>
            <dt>Physical camera identity</dt><dd>Not reported</dd>
            <dt>Capture timestamp</dt><dd>Not reported</dd>
            <dt>Coordinate frame</dt><dd>Not reported</dd>
            <dt>Calibration ID</dt><dd>Not reported</dd>
          </dl>
          <p className="mt-1">A configured image topic does not identify a head, wrist or base camera. No perception target is available from this image alone.</p>
        </details>
      </div>
    </div>
  );
};

export default Camera;
