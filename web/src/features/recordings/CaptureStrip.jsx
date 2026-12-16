import React, { useCallback, useEffect, useRef, useState } from "react";
import { Link } from "react-router-dom";

import { fetchRecordingsStatus, startRecording, stopRecording } from "./recordingsApi";
import { BACKEND, HEALTH, deriveCapture } from "./captureStrip";
import { monotonicNowMs } from "../../shared/motion/robotClock";
import { useT } from "../../shared/i18n/i18n";

export const CAPTURE_POLL_MS = 2000;

/**
 * Capture strip: episode label, stream health, Record and Stop, link to
 * Recordings. It uses the existing recordings API only.
 *
 * - `streams` is the stream health input: [{ id, label, receivedAtMs,
 *   staleAfterMs }] with local monotonic receipt times. With none, every
 *   stream is unknown and Record stays off.
 * - `topics` is the explicit list to record. The strip never records all topics.
 * - Nothing starts by itself: not on mount, not after a reconnect, not after
 *   a failed request. Stop is available whenever a recording is running.
 *
 * It is not mounted on any page yet; the mount point waits for the Upper Body
 * page and for the recorder contract to be confirmed.
 */
const CaptureStrip = ({ streams = [], topics = [], now = monotonicNowMs, pollMs = CAPTURE_POLL_MS }) => {
  const { t } = useT();
  const [label, setLabel] = useState("");
  const [apiStatus, setApiStatus] = useState(null); // null: unknown
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [nowMs, setNowMs] = useState(() => now());
  const alive = useRef(true);

  const refresh = useCallback(async () => {
    try {
      const body = await fetchRecordingsStatus();
      if (alive.current) setApiStatus(body);
    } catch {
      // A failed ask means the recorder state is unknown, never "idle".
      if (alive.current) setApiStatus(null);
    }
  }, []);

  useEffect(() => {
    alive.current = true;
    refresh();
    const poll = setInterval(refresh, pollMs);
    const tick = setInterval(() => setNowMs(now()), 250);
    return () => {
      alive.current = false;
      clearInterval(poll);
      clearInterval(tick);
    };
  }, [refresh, pollMs, now]);

  const view = deriveCapture({ streams, topics, label, apiStatus, nowMs });

  const onRecord = async () => {
    if (!view.canRecord || busy) return;
    setBusy(true);
    setError("");
    try {
      await startRecording({ name: view.label, description: `Episode: ${view.label}`, topics });
    } catch (e) {
      setError(e.message);
    } finally {
      setBusy(false);
      refresh();
    }
  };

  const onStop = async () => {
    if (!view.canStop || busy) return;
    setBusy(true);
    setError("");
    try {
      await stopRecording();
    } catch (e) {
      setError(e.message);
    } finally {
      setBusy(false);
      refresh();
    }
  };

  const recording = view.backend === BACKEND.RECORDING;
  return (
    <section className="dashboard-card p-4" data-testid="capture-strip">
      <div className="flex flex-wrap items-center gap-3">
        <label className="text-xs uppercase tracking-wider text-themeTextGray" htmlFor="capture-label">
          {t("Episode label")}
        </label>
        <input
          id="capture-label"
          data-testid="capture-label"
          className="rounded-lg border border-borderSubtle bg-bgSurface px-2 py-1 text-sm text-textWhiteHover"
          value={label}
          disabled={recording}
          maxLength={64}
          onChange={(e) => setLabel(e.target.value)}
        />
        <button type="button" data-testid="capture-record" disabled={!view.canRecord || busy} onClick={onRecord}>
          {t("Record")}
        </button>
        <button type="button" data-testid="capture-stop" disabled={!view.canStop || busy} onClick={onStop}>
          {t("Stop")}
        </button>
        <Link to="/recordings" data-testid="capture-link">
          {t("Recordings")}
        </Link>
      </div>

      <p className="mt-2 text-sm" data-testid="capture-state">
        {view.backend === BACKEND.UNKNOWN && t("Recorder state is unknown")}
        {view.backend === BACKEND.IDLE && t("Not recording")}
        {recording && `${t("Recording")}: ${view.activeRecording.name}`}
      </p>

      <ul className="mt-2 flex flex-wrap gap-3 text-sm" data-testid="capture-streams">
        {view.streams.length === 0 && <li>{t("No streams configured")}</li>}
        {view.streams.map((s) => (
          <li key={s.id} data-testid={`capture-stream-${s.id}`}>
            {s.label}: {t(s.health === HEALTH.NO_DATA ? "Unknown" : s.health)}
          </li>
        ))}
      </ul>

      {!view.canRecord && !recording && (
        <p className="mt-2 text-xs text-themeTextGray" data-testid="capture-blockers">
          {view.blockers.map(t).join(". ")}
        </p>
      )}
      {error && (
        <p role="alert" className="mt-2 text-sm text-statusRed" data-testid="capture-error">
          {error}
        </p>
      )}
    </section>
  );
};

export default CaptureStrip;
