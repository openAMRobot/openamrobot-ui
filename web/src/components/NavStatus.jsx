import React, { useEffect, useRef, useState } from "react";
import { useRos, useRosStatus, useRuntimeConfig } from "../app/App";
import { AppConfig } from "../shared/constants";
import { subscribeAbort } from "../shared/motion/abortBus";
import { getCommandStamp, useMotionGate } from "../shared/motion/motionGate";
import { monotonicNowMs, toSeconds } from "../shared/motion/robotClock";
import { goalIdKey } from "../shared/navigation/goalIdKey";
import { evaluateRead, stampKey } from "../shared/navigation/navStatusRead";

// How often the read-only navigation state is re-evaluated while connected:
// it expires READ_WINDOW_MS after the last /navigation/status message.
const READ_TICK_MS = 250;

const STATUS_CODES = {
  0: {
    label: "Unknown",
    color: "text-themeTextGray",
    dot: "bg-themeTextGray",
    explain: "No goal has been sent yet, or its status hasn't arrived. Send a goal from the map.",
  },
  1: {
    label: "Accepted",
    color: "text-statusBlue",
    dot: "bg-statusBlue",
    explain: "The robot's navigation system accepted the goal and is about to start planning and moving.",
  },
  2: {
    label: "Navigating",
    color: "text-statusGreen",
    dot: "bg-statusGreen",
    explain: "The robot is actively following a path toward the goal.",
  },
  3: {
    label: "Canceling",
    color: "text-statusYellow",
    dot: "bg-statusYellow",
    explain: "A cancel request was sent; the robot is stopping the current goal.",
  },
  4: {
    label: "Succeeded",
    color: "text-statusGreen",
    dot: "bg-statusGreen",
    explain: "The robot reached the goal — within the distance that counts as \"close enough.\"",
  },
  5: {
    label: "Canceled",
    color: "text-themeTextGray",
    dot: "bg-themeTextGray",
    explain: "The goal was stopped before completion — by the Cancel button or a new goal overriding it. Not an error; send a new goal to continue.",
  },
  6: {
    label: "Failed",
    color: "text-statusRed",
    dot: "bg-statusRed",
    explain: "The robot's navigation system couldn't complete the goal — usually no valid path was found, it tried to recover and couldn't, or the robot wasn't sure enough of its position to navigate safely. Check that the robot's position estimate looks accurate and the goal isn't inside an obstacle, then retry.",
  },
};

const getStatusInfo = (status, stopRequested) => {
  if (status === 6 && stopRequested) {
    return {
      ...STATUS_CODES[6],
      label: "Aborted after Stop (software)",
      color: "text-themeTextGray",
      dot: "bg-themeTextGray",
      explain: "The operator requested Stop (software), and the backend reported that the goal aborted.",
    };
  }
  return STATUS_CODES[status] || STATUS_CODES[0];
};

const NavStatus = ({ onCancelGoal }) => {
  const ros = useRos();
  const linkStatus = useRosStatus();
  const { lock } = useMotionGate();
  const { config } = useRuntimeConfig();
  const telemetryAvailable = config.demoMode || lock !== "unknown";
  const [navStatus, setNavStatus] = useState(0);
  const [distRemaining, setDistRemaining] = useState(null);
  const [history, setHistory] = useState([]);
  const [showExplain, setShowExplain] = useState(false);
  const [stopRequested, setStopRequested] = useState(false);
  // Display-only state for the goal this client was tracking, from
  // /navigation/status (#107). Shown only while navStatus has nothing.
  const [read, setRead] = useState({ status: 0, distance: null });
  const trackedStamp = useRef(null);
  const lastRead = useRef({ message: null, receivedAtMs: null });
  const activeGoal = useRef(null);
  const terminalGoal = useRef(null);
  const stoppedGoal = useRef(null);
  const unconfirmedGoal = useRef(null);

  useEffect(() => setShowExplain(false), [navStatus, read.status]);

  useEffect(() => subscribeAbort((reason) => {
    if (reason === "Stop (software)" && activeGoal.current !== null) {
      stoppedGoal.current = activeGoal.current;
      setStopRequested(true);
    }
  }), []);

  useEffect(() => {
    setNavStatus(0);
    setDistRemaining(null);
    setStopRequested(false);
    setRead({ status: 0, distance: null });
    lastRead.current = { message: null, receivedAtMs: null };
    activeGoal.current = null;
    if (linkStatus !== "connected" || !telemetryAvailable || !ros || !window.ROSLIB) return;

    const statusTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.NAV_STATUS_TOPIC,
      messageType: "action_msgs/GoalStatusArray",
    });
    const feedbackTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.NAV_FEEDBACK_TOPIC,
      messageType: "nav2_msgs/action/NavigateToPose_FeedbackMessage",
    });

    statusTopic.subscribe(({ status_list }) => {
      const latest = status_list?.[status_list.length - 1];
      if (!latest) {
        activeGoal.current = null;
        trackedStamp.current = null;
        setNavStatus(0);
        setDistRemaining(null);
        setStopRequested(false);
        return;
      }

      // Acceptance stamp of the newest goal: what /navigation/status carries as
      // task.goal_stamp. Kept across a link loss on purpose — it is the goal
      // the client was tracking when the link went down.
      trackedStamp.current = stampKey(latest.goal_info?.stamp);
      const id = latest.goal_info?.goal_id;
      const key = goalIdKey(id?.uuid) ?? id?.id ?? "";
      const terminal = [4, 5, 6].includes(latest.status);
      if (!terminal && key && terminalGoal.current === key) return;
      if (!terminal && key && unconfirmedGoal.current?.key === key) {
        unconfirmedGoal.current.status = latest.status;
        return;
      }
      unconfirmedGoal.current = null;

      if (activeGoal.current !== key || terminal) setDistRemaining(null);
      activeGoal.current = terminal ? null : key;
      setNavStatus(latest.status);
      const stopped = Boolean(key && stoppedGoal.current === key);
      setStopRequested(stopped);

      if (terminal && terminalGoal.current !== key) {
        terminalGoal.current = key;
        const statusInfo = getStatusInfo(latest.status, stopped);
        setHistory((prev) => [
          { label: statusInfo.label, color: statusInfo.color, stamp: new Date().toLocaleTimeString() },
          ...prev,
        ].slice(0, 5));
      }
    });

    feedbackTopic.subscribe((msg) => {
      const id = msg?.goal_id;
      const key = goalIdKey(id?.uuid) ?? id?.id;
      const distance = msg?.feedback?.distance_remaining;
      if (key && unconfirmedGoal.current?.key === key && Number.isFinite(distance)) {
        const { status } = unconfirmedGoal.current;
        unconfirmedGoal.current = null;
        activeGoal.current = key;
        setNavStatus(status);
      }
      if (activeGoal.current !== null && (!key || key === activeGoal.current) && Number.isFinite(distance)) {
        setDistRemaining(distance.toFixed(2));
      }
    });

    // Read-only navigation state (#107): a latched 2 Hz heartbeat from the
    // platform. Display only — it never writes history, never touches
    // activeGoal/terminalGoal and is not used by the queue, missions, Blockly
    // or dock standby. A message counts only when task.goal_stamp equals the
    // acceptance stamp of the goal this client was tracking, it arrived within
    // the heartbeat window and its header stamp is fresh.
    const recomputeRead = () => {
      const { message, receivedAtMs } = lastRead.current;
      const robotStamp = getCommandStamp();
      const next = evaluateRead({
        message,
        trackedStamp: trackedStamp.current,
        receivedAtMs,
        nowMs: monotonicNowMs(),
        robotNowS: robotStamp ? toSeconds(robotStamp) : null,
      });
      setRead((prev) =>
        prev.status === next.status && prev.distance === next.distance ? prev : next,
      );
    };
    const navigationStatusTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.NAVIGATION_STATUS_TOPIC,
      messageType: "openamr_nav_msgs/NavigationStatus",
    });
    navigationStatusTopic.subscribe((message) => {
      lastRead.current = { message, receivedAtMs: monotonicNowMs() };
      recomputeRead();
    });
    const readTimer = setInterval(recomputeRead, READ_TICK_MS);

    return () => {
      if (activeGoal.current) unconfirmedGoal.current = { key: activeGoal.current };
      statusTopic.unsubscribe();
      feedbackTopic.unsubscribe();
      navigationStatusTopic.unsubscribe();
      clearInterval(readTimer);
    };
  }, [ros, linkStatus, telemetryAvailable]);

  // The action status topic always wins when it has said something; the
  // read-only state only fills the Unknown the card shows while it is silent.
  const shownStatus = navStatus !== 0 ? navStatus : read.status;
  const shownDistance = navStatus !== 0 ? distRemaining : read.distance;
  const statusInfo = getStatusInfo(shownStatus, stopRequested);
  const { label, color, dot, explain } = statusInfo;
  const isActive = shownStatus === 1 || shownStatus === 2 || shownStatus === 3;

  return (
    <div className="dashboard-card px-4 py-1.5 font-[RobotoMono]">
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-3">
          <div className="relative flex h-2.5 w-2.5">
            {isActive && (
              <span
                className={`absolute inline-flex h-full w-full animate-ping rounded-full ${dot} opacity-60`}
              />
            )}
            <span
              className={`relative inline-flex h-2.5 w-2.5 rounded-full ${dot}`}
            />
          </div>
          <div>
            <span className="text-xs uppercase tracking-wider text-themeTextGray">
              Navigation{" "}
            </span>
            <span className={`text-sm font-semibold ${color}`}>{label}</span>
            <button
              onClick={() => setShowExplain((v) => !v)}
              aria-label="What does this status mean?"
              title="What does this status mean?"
              className="ml-1.5 inline-flex h-4 w-4 items-center justify-center rounded-full border border-borderSubtle text-[10px] text-themeTextGray hover:border-themeBlue hover:text-themeBlue"
            >
              ?
            </button>
            {isActive && shownDistance !== null && (
              <span className="ml-3 text-xs text-themeTextGray">
                {shownDistance}m remaining
              </span>
            )}
          </div>
        </div>

        {isActive && (
          <button
            onClick={onCancelGoal}
            className="rounded-lg border border-statusRed px-3 py-1 text-xs text-statusRed transition-colors hover:bg-statusRed hover:text-white"
          >
            Cancel
          </button>
        )}
      </div>

      {showExplain && (
        <p className="mt-1 border-t border-borderSubtle pt-1 text-[11px] leading-snug text-themeTextGray">
          {explain}
        </p>
      )}

      {history.length > 0 && (
        <div className="mt-1 flex max-h-[22px] flex-wrap gap-2 overflow-hidden border-t border-borderSubtle pt-1">
          {history.map((item, index) => {
            return (
              <span
                key={`${item.stamp}-${index}`}
                className={`rounded border border-borderSubtle bg-bgSurface px-2 py-0.5 text-[10px] ${item.color}`}
              >
                {item.stamp} {item.label}
              </span>
            );
          })}
        </div>
      )}
    </div>
  );
};

export default NavStatus;
