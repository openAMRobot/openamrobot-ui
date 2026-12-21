/**
 * Read-only navigation state for the Navigation card after a reconnect (#107).
 *
 * /navigation/status (openamr_nav_msgs/NavigationStatus, contract v2) is a
 * RELIABLE, TRANSIENT_LOCAL message the platform's navigation_status_node
 * publishes on every change and as a 2 Hz heartbeat. Its task.state and
 * task.goal_stamp describe the newest goal on the Nav2 action server, where
 * goal_stamp is the goal_info.stamp of that goal on
 * /navigate_to_pose/_action/status — the same action server whose status the
 * UI relay forwards.
 *
 * This is display only: nothing here can complete, cancel or advance a
 * mission, the waypoint queue, Blockly or dock standby; they stay on the
 * action status topic. The match is by acceptance stamp, not by goal UUID
 * (the message has no UUID; requested in interfaces#53).
 */
import { toSeconds } from "../motion/robotClock";

// No message within the heartbeat window: three heartbeats at 2 Hz.
export const READ_WINDOW_MS = 1500;

// NavTaskStatus.state -> the status codes the card already uses
// (action_msgs/GoalStatus): 2 ACTIVE and 3 RECOVERING -> Navigating (2);
// 4 SUCCEEDED -> Succeeded (4); 5 ABORTED -> Failed (6);
// 6 CANCELED -> Canceled (5). UNKNOWN and IDLE carry no goal state.
const TASK_STATE_TO_STATUS = { 2: 2, 3: 2, 4: 4, 5: 6, 6: 5 };

/** Comparable key of a builtin_interfaces/Time; a zero stamp is "no stamp". */
export const stampKey = (stamp) => {
  const sec = Number(stamp?.sec);
  const nanosec = Number(stamp?.nanosec ?? 0);
  if (!Number.isFinite(sec) || !Number.isFinite(nanosec)) return null;
  if (sec === 0 && nanosec === 0) return null;
  return `${sec}.${nanosec}`;
};

const UNKNOWN = { status: 0, distance: null };

/**
 * What the card may show from a /navigation/status message.
 *
 * status 0 (Unknown) and no distance unless ALL of these hold:
 * - the client is tracking a goal (trackedStamp, the acceptance stamp of the
 *   goal from the action status topic);
 * - the message arrived within the heartbeat window (receivedAtMs / nowMs);
 * - its header.stamp is present and not older than the window on robot time
 *   (robotNowS; when the robot clock is not synced this check is skipped and
 *   only the receive time counts);
 * - task.goal_stamp is that tracked goal's stamp: another stamp means another
 *   goal has run since and the client's own goal reads Unknown;
 * - task.state maps to a state the card shows.
 */
export const evaluateRead = ({
  message,
  trackedStamp,
  receivedAtMs,
  nowMs,
  robotNowS,
  windowMs = READ_WINDOW_MS,
}) => {
  if (!message || !trackedStamp) return UNKNOWN;
  if (!Number.isFinite(receivedAtMs) || !Number.isFinite(nowMs)) return UNKNOWN;
  if (nowMs - receivedAtMs > windowMs) return UNKNOWN;

  const headerSec = toSeconds(message.header?.stamp);
  if (!Number.isFinite(headerSec) || headerSec <= 0) return UNKNOWN;
  if (
    Number.isFinite(robotNowS) &&
    headerSec < robotNowS - windowMs / 1000
  ) {
    return UNKNOWN;
  }

  if (stampKey(message.task?.goal_stamp) !== trackedStamp) return UNKNOWN;

  const status = TASK_STATE_TO_STATUS[Number(message.task?.state)] ?? 0;
  if (!status) return UNKNOWN;

  const distance = Number(message.task?.distance_remaining);
  return {
    status,
    distance:
      status === 2 && Number.isFinite(distance) && distance >= 0
        ? distance.toFixed(2)
        : null,
  };
};
