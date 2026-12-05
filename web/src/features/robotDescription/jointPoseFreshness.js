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
export const POSE_LIVE = "live";

/**
 * @param {object} input
 * @param {object} input.values        joint name -> position, only what arrived
 * @param {boolean} input.liveConnected whether the subscription is open
 * @param {number|null} input.lastUpdateAt when the last message arrived (ms)
 * @param {string[]} input.expected    joints the model has
 * @param {number} [input.now]         injectable clock for tests
 * @returns {{status: string, missing: string[], ageMs: number|null, applicable: object}}
 */
export function jointPoseState({ values, liveConnected, lastUpdateAt, expected = [], now = Date.now() }) {
  const reported = Object.keys(values || {});
  const missing = expected.filter((name) => !reported.includes(name));

  // Nothing has ever arrived, or the transport is gone: no pose to show.
  if (!liveConnected || lastUpdateAt == null || reported.length === 0) {
    return { status: POSE_UNKNOWN, missing, ageMs: null, applicable: {} };
  }

  const ageMs = Math.max(0, now - lastUpdateAt);
  if (ageMs > JOINT_STALE_AFTER_MS) {
    return { status: POSE_STALE, missing, ageMs, applicable: {} };
  }

  // A partial sample is current for the joints it carries and unknown for the
  // rest; the caller decides whether a partial pose is good enough to draw, and
  // `missing` says exactly what is absent.
  return { status: POSE_LIVE, missing, ageMs, applicable: { ...values } };
}

/** A short, honest label for the panel. */
export function poseLabel({ status, ageMs }) {
  if (status === POSE_LIVE) return "Pose live";
  if (status === POSE_STALE) return `Pose stale (${Math.round((ageMs || 0) / 100) / 10}s)`;
  return "Pose unavailable";
}
