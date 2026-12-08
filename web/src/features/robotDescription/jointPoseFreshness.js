import { useEffect, useState } from "react";

/**
 * What a joint-driven pose may be shown as, given what has actually arrived.
 *
 * Three states, and the distinction is the point: a joint the robot has not
 * reported is NOT zero, and a pose built from old values is not current. The
 * published review of RC2-U05a found the 3D view applying seeded zeros while the
 * status cards said UNKNOWN; this function is where that cannot happen again.
 *
 * Kept pure and separate from the hook so it can be tested without ROS, and so
 * the same rule can move into RC2-U04's shared adapter when that lands rather
 * than being re-derived per panel.
 */

/** How old a joint-state message may be and still count as current. */
export const JOINT_STALE_AFTER_MS = 1000;

/** The robot's own status for want of a joint sample. Never a number. */
export const POSE_UNKNOWN = "unknown";
export const POSE_STALE = "stale";
export const POSE_PARTIAL = "partial";
export const POSE_LIVE = "live";

/** How often freshness is re-evaluated while a panel is open. */
export const FRESHNESS_TICK_MS = 400;

/**
 * @param {object} input
 * @param {object} input.values        joint name -> position, only what arrived
 * @param {boolean} input.liveConnected whether the subscription is open
 * @param {number|null} input.lastUpdateAt when the last message arrived (ms)
 * @param {object} [input.timestamps]  joint name -> when its own value arrived (ms)
 * @param {string[]} [input.sampleJoints] joints the most recent message carried
 * @param {string[]} input.expected    joints the model has
 * @param {number} [input.now]         injectable clock for tests
 * @returns {{status: string, missing: string[], ageMs: number|null, applicable: object}}
 */
export function jointPoseState({
  values,
  timestamps,
  sampleJoints,
  liveConnected,
  lastUpdateAt,
  expected = [],
  now = Date.now(),
}) {
  const reported = Object.keys(values || {});
  // A joint can be present in the merged map and still be absent from the sample
  // just received; that is a partial pose, not a live one.
  const inSample = sampleJoints ? new Set(sampleJoints) : null;
  const missing = expected.filter((name) =>
    inSample ? !inSample.has(name) : !reported.includes(name),
  );

  // Freshness is per joint. One timestamp for the whole map means a partial
  // message refreshes joints it never mentioned: send A and B, then A alone, and B
  // is presented as current on the strength of a message that did not contain it
  // (review of RC2-U05a, 8 Dec).
  const ageOf = (name) => {
    const at = timestamps ? timestamps[name] : undefined;
    const stamp = at ?? lastUpdateAt;
    return stamp == null ? null : Math.max(0, now - stamp);
  };
  const ages = reported.map(ageOf).filter((a) => a !== null);
  const ageMs = ages.length ? Math.max(...ages) : null;

  // Nothing has ever arrived, or the transport is gone: no pose to show.
  if (!liveConnected || lastUpdateAt == null || reported.length === 0) {
    return { status: POSE_UNKNOWN, missing, ageMs: null, applicable: {} };
  }

  // The worst joint decides. A pose is only as current as its oldest part.
  if (ageMs != null && ageMs > JOINT_STALE_AFTER_MS) {
    return { status: POSE_STALE, missing, ageMs, applicable: {} };
  }

  // A partial sample is NOT "live": some of the model has no current value, and
  // calling that live is the same lie in a smaller font. It is its own state, so
  // the badge can say so while the joints that did arrive are still drawn.
  const status = missing.length > 0 ? POSE_PARTIAL : POSE_LIVE;
  return { status, missing, ageMs, applicable: { ...values } };
}

/** A short, honest label for the panel. */
export function poseLabel({ status, ageMs, missing = [] }) {
  if (status === POSE_LIVE) return "Pose live";
  if (status === POSE_PARTIAL) {
    return `Pose partial (${missing.length} joint${missing.length === 1 ? "" : "s"} unreported)`;
  }
  if (status === POSE_STALE) return `Pose stale (${Math.round((ageMs || 0) / 100) / 10}s)`;
  return "Pose unavailable";
}

/** True when the pose may be drawn as current. */
export const poseIsCurrent = (status) => status === POSE_LIVE || status === POSE_PARTIAL;

/**
 * A clock that ticks, so freshness is re-evaluated when nothing else changes.
 *
 * Without this the badge is only recomputed when a message arrives - so a stream
 * that stops while the socket stays open leaves "Pose live" on screen forever,
 * which is exactly the failure this panel exists to prevent (review, RC2-U05a).
 */
export function useFreshnessNow(intervalMs = FRESHNESS_TICK_MS) {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), intervalMs);
    return () => clearInterval(timer);
  }, [intervalMs]);
  return now;
}
