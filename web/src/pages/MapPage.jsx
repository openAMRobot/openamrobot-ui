import React, { useState, useRef, useEffect, useCallback } from "react";
import { ToastContainer, toast } from "react-toastify";
import "react-toastify/dist/ReactToastify.css";

import { useRos, useRosStatus, useRuntimeConfig } from "../app/App";
import { AppConfig } from "../shared/constants";

import Map from "../components/Map";
import Camera from "../components/Camera";
import Joystick from "../components/Joystick";
import RobotState from "../components/RobotState";
import DockingControl from "../components/DockingControl";
import NavStatus from "../components/NavStatus";
import LocalizationStatus from "../components/LocalizationStatus";
import MapLayers from "../components/MapLayers";
import SystemAlerts from "../components/SystemAlerts";
import WaypointLibrary from "../components/WaypointLibrary";
import SpeedPresets from "../components/SpeedPresets";
import useSavedWaypoints from "../shared/hooks/useSavedWaypoints";
import useKeepoutZones from "../shared/hooks/useKeepoutZones";
import { softwareStop } from "../shared/motion/softwareStop";
import { subscribeAbort } from "../shared/motion/abortBus";
import { useMotionGate } from "../shared/motion/motionGate";
import { navGoalBlockedReason } from "../shared/motion/navGoalGate";
import { hasBounds, isPoseInside } from "../shared/map/mapBounds";
import { awaitConfirmedRelease } from "../shared/map/confirmedLockCheck";

const INITIAL_POSE_COV = [
  0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.0685,
];

const MapPage = () => {
  const ros = useRos();
  const linkStatus = useRosStatus();
  const { config } = useRuntimeConfig();
  const mapRef = useRef(null);

  // mode: null | 'goal' | 'pose' | 'waypoint'
  const [mode, setModeState] = useState(null);
  const modeRef = useRef(null);
  const setMode = (m) => {
    modeRef.current = m;
    setModeState(m);
  };

  const [maxSpeed, setMaxSpeed] = useState(config.maxLinearSpeed);
  const goalBlockedReason = navGoalBlockedReason(useMotionGate());

  const [waypointQueue, setWaypointQueueState] = useState([]);
  const waypointQueueRef = useRef([]);
  const setWaypointQueue = (updater) => {
    const next =
      typeof updater === "function"
        ? updater(waypointQueueRef.current)
        : updater;
    waypointQueueRef.current = next;
    setWaypointQueueState(next);
  };

  const [queueExecuting, setQueueExecuting] = useState(false);
  const queueExecutingRef = useRef(false);
  const queueIdxRef = useRef(0);
  const terminalGoalRef = useRef(null);
  // True while a goal is accepted/running, from the action status list. Used
  // only to ask before a manual goal replaces it (see sendManualGoal).
  const activeGoalRef = useRef(false);
  // Cancel function of a confirmed goal waiting for a fresh stop-lock read.
  const pendingConfirmRef = useRef(null);

  const { waypoints, addWaypoint, removeWaypoint } = useSavedWaypoints();
  // Zones are managed on the Config page; calling the hook here just re-pushes
  // the stored zones onto the map overlay whenever the Map page (re)mounts.
  useKeepoutZones();
  const waypointsRef = useRef(waypoints);
  useEffect(() => {
    waypointsRef.current = waypoints;
  }, [waypoints]);

  // Draw every queued waypoint on the map, not just the single in-flight goal.
  useEffect(() => {
    window.NAV2D?.setQueuedWaypoints?.(waypointQueue);
  }, [waypointQueue]);

  const goalPoseTopic = useRef(null);
  const initialPoseTopic = useRef(null);
  const cancelClient = useRef(null);
  const pendingInitialPoseRef = useRef(false);

  useEffect(() => {
    if (!ros || !window.ROSLIB) return;

    goalPoseTopic.current = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.GOAL_POSE_TOPIC,
      messageType: "geometry_msgs/PoseStamped",
    });

    initialPoseTopic.current = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.INITIAL_POSE_TOPIC,
      messageType: "geometry_msgs/PoseWithCovarianceStamped",
    });

    cancelClient.current = new window.ROSLIB.Service({
      ros,
      name: AppConfig.NAV_CANCEL_GOAL_SERVICE,
      serviceType: "action_msgs/CancelGoal",
    });

    const amclTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.AMCL_POSE_TOPIC,
      messageType: "geometry_msgs/PoseWithCovarianceStamped",
    });
    amclTopic.subscribe(() => {
      if (!pendingInitialPoseRef.current) return;
      pendingInitialPoseRef.current = false;
      toast.success("Robot's position estimate updated");
    });

    return () => amclTopic.unsubscribe();
  }, [ros]);

  // Nav status: advance waypoint queue on Succeeded
  useEffect(() => {
    if (linkStatus !== "connected" || !ros || !window.ROSLIB) {
      window.NAV2D?.clearGoalPose?.();
      window.NAV2D?.clearPath?.();
      return;
    }

    const statusTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.NAV_STATUS_TOPIC,
      messageType: "action_msgs/GoalStatusArray",
    });

    statusTopic.subscribe((msg) => {
      if (!msg.status_list?.length) return;
      const latest = msg.status_list[msg.status_list.length - 1];
      activeGoalRef.current = [1, 2, 3].includes(latest.status);
      if (![4, 5, 6].includes(latest.status)) return;
      const key = latest.goal_info?.goal_id?.uuid?.join("-");
      if (key && terminalGoalRef.current === key) return;
      terminalGoalRef.current = key;
      window.NAV2D?.clearGoalPose?.();
      window.NAV2D?.clearPath?.();
      if (!queueExecutingRef.current) return;

      if (latest.status === 4) {
        const next = queueIdxRef.current + 1;
        if (next < waypointQueueRef.current.length) {
          queueIdxRef.current = next;
          if (!publishGoal(waypointQueueRef.current[next])) {
            queueExecutingRef.current = false;
            setQueueExecuting(false);
            return;
          }
          toast.info(
            `Waypoint ${next + 1} / ${waypointQueueRef.current.length}`,
          );
        } else {
          queueExecutingRef.current = false;
          setQueueExecuting(false);
          setWaypointQueue([]);
          toast.success("All waypoints complete!");
        }
      } else if (latest.status === 5 || latest.status === 6) {
        queueExecutingRef.current = false;
        setQueueExecuting(false);
        toast.warn("Queue stopped: goal was canceled or failed");
      }
    });

    return () => statusTopic.unsubscribe();
  }, [ros, linkStatus]);

  // Manual goals: map click in goal mode, context menu, saved waypoint, Home.
  // The waypoint queue and missions never come through here.
  //
  // 1. Refused before any question: goals blocked by the stop lock, or a pose
  //    outside the map. Nothing is asked for a goal that would not be sent.
  // 2. No active goal: sent at once, as before.
  // 3. An active goal: the operator is asked before it is replaced. The
  //    dialog (window.confirm) freezes the page, so the gate still holds the
  //    lock state from before it; after "OK" the goal waits for a fresh
  //    released stop-lock read (shared/map/confirmedLockCheck.js) and then
  //    goes through publishGoal(), which checks the gate and bounds again.
  //
  // Returns "refused", "declined", "pending" or "sent"; onSent runs when the
  // goal is published.
  const sendManualGoal = (pose, onSent = () => {}) => {
    const blocked = navGoalBlockedReason();
    if (blocked) {
      toast.warn(`Goal not sent: ${blocked}`);
      return "refused";
    }
    const bounds = window.NAV2D?.mapBounds;
    if (hasBounds(bounds) && !isPoseInside(pose, bounds)) {
      toast.warn("Goal not sent: outside the map");
      return "refused";
    }
    if (!activeGoalRef.current) {
      if (!publishGoal(pose)) return "refused";
      onSent();
      return "sent";
    }
    const replace = window.confirm(
      "A navigation goal is already active. Replace it with this new goal?",
    );
    if (!replace) return "declined";
    pendingConfirmRef.current?.();
    pendingConfirmRef.current = awaitConfirmedRelease({
      ros,
      onResult: (result) => {
        pendingConfirmRef.current = null;
        if (!result.ok) {
          if (result.reason !== "cancelled") toast.warn(`Goal not sent: ${result.reason}`);
          return;
        }
        if (publishGoal(pose)) onSent();
      },
    });
    return "pending";
  };

  // A confirmed goal still waiting must not outlive the page.
  useEffect(() => () => pendingConfirmRef.current?.(), []);

  // Every Nav2 goal from this page goes through here. While the stop lock is
  // engaged or unknown no goal is sent (shared/motion/navGoalGate.js), so no
  // goal can wait and run after Resume. A pose outside the map message's
  // occupancy grid is refused before publishing, so it cannot pre-empt a goal.
  // Returns true when the goal was sent.
  const publishGoal = (pose) => {
    const blocked = navGoalBlockedReason();
    if (blocked) {
      toast.warn(`Goal not sent: ${blocked}`);
      return false;
    }
    const bounds = window.NAV2D?.mapBounds;
    if (hasBounds(bounds) && !isPoseInside(pose, bounds)) {
      toast.warn("Goal not sent: outside the map");
      return false;
    }
    if (!goalPoseTopic.current) return false;
    goalPoseTopic.current.publish(
      new window.ROSLIB.Message({
        header: { frame_id: "map", stamp: { sec: 0, nanosec: 0 } },
        pose: {
          position: { x: pose.position.x, y: pose.position.y, z: 0 },
          orientation: {
            x: 0,
            y: 0,
            z: pose.orientation.z,
            w: pose.orientation.w,
          },
        },
      }),
    );
    window.NAV2D?.setGoalPose?.(pose);
    return true;
  };

  const goToWaypoint = useCallback((wp) => {
    sendManualGoal(
      {
        position: { x: wp.x, y: wp.y, z: 0 },
        orientation: { x: 0, y: 0, z: wp.z, w: wp.w },
      },
      () => toast.success(`Navigating to "${wp.name}"`),
    );
  }, []);

  // The three map right-click context-menu actions (Map.jsx's onContext*
  // props) — each reuses the exact same publish/topic logic as the
  // corresponding mode-button flow above, just without requiring a mode to
  // be active first or a heading drag (orientation defaults to identity).
  const sendGoalAt = (pose) => {
    sendManualGoal(pose, () =>
      toast.success(
        `Goal: (${pose.position.x.toFixed(2)}, ${pose.position.y.toFixed(2)}) m`,
      ),
    );
  };

  const saveWaypointAt = (name, pose) => {
    addWaypoint(name, {
      x: pose.position.x,
      y: pose.position.y,
      z: pose.orientation.z,
      w: pose.orientation.w,
    });
    toast.success(`Saved "${name}"`);
  };

  const setInitialPoseAt = (pose) => {
    if (!initialPoseTopic.current) return;
    initialPoseTopic.current.publish(
      new window.ROSLIB.Message({
        header: { frame_id: "map", stamp: { sec: 0, nanosec: 0 } },
        pose: {
          pose: {
            position: { x: pose.position.x, y: pose.position.y, z: 0 },
            orientation: {
              x: 0,
              y: 0,
              z: pose.orientation.z,
              w: pose.orientation.w,
            },
          },
          covariance: INITIAL_POSE_COV,
        },
      }),
    );
    pendingInitialPoseRef.current = true;
    window.NAV2D?.clearTrail?.();
    window.NAV2D?.clearGoalPose?.();
    toast.success(
      `Initial pose set: (${pose.position.x.toFixed(2)}, ${pose.position.y.toFixed(2)}) m`,
    );
  };

  // Clicking a saved-waypoint pin on the map fires this — set once (not
  // re-registered every render) and reading the latest list via a ref, the
  // same pattern modeRef/waypointQueueRef already use in this file.
  useEffect(() => {
    if (!window.NAV2D) return undefined;
    window.NAV2D._savedWaypointClickCallback = (id) => {
      const wp = waypointsRef.current.find((w) => w.id === id);
      if (wp) goToWaypoint(wp);
    };
    return () => {
      window.NAV2D._savedWaypointClickCallback = null;
    };
  }, [goToWaypoint]);

  const deactivateMode = useCallback(() => {
    if (window.NAV2D) {
      window.NAV2D.arePointsSettable = false;
      window.NAV2D._poseCallback = null;
    }
    setMode(null);
  }, []);

  // Install the direct NAV2D callback — fires synchronously from stagemouseup,
  // no DOM bubbling or setTimeout needed.
  const installCallback = useCallback(() => {
    if (!window.NAV2D) return;
    window.NAV2D._poseCallback = (pose) => {
      const m = modeRef.current;
      if (m === "goal") {
        const outcome = sendManualGoal(pose, () =>
          toast.success(
            `Goal: (${pose.position.x.toFixed(2)}, ${pose.position.y.toFixed(
              2,
            )}) m`,
          ),
        );
        // A refused or declined goal keeps goal mode armed for another pick.
        if (outcome === "refused" || outcome === "declined") return;
        // Goal mode is one-shot: once a goal is sent or waiting for its
        // stop-lock read, a later touch or click must not send another.
        deactivateMode();
      } else if (m === "pose") {
        if (!initialPoseTopic.current) return;
        initialPoseTopic.current.publish(
          new window.ROSLIB.Message({
            header: { frame_id: "map", stamp: { sec: 0, nanosec: 0 } },
            pose: {
              pose: {
                position: { x: pose.position.x, y: pose.position.y, z: 0 },
                orientation: {
                  x: 0,
                  y: 0,
                  z: pose.orientation.z,
                  w: pose.orientation.w,
                },
              },
              covariance: INITIAL_POSE_COV,
            },
          }),
        );
        pendingInitialPoseRef.current = true;
        if (window.NAV2D?.clearTrail) window.NAV2D.clearTrail();
        window.NAV2D?.clearGoalPose?.();
        toast.success(
          `Initial pose set: (${pose.position.x.toFixed(
            2,
          )}, ${pose.position.y.toFixed(2)}) m`,
        );
        deactivateMode();
      } else if (m === "waypoint") {
        window.NAV2D?.clearGoalPose?.();
        const idx = waypointQueueRef.current.length;
        setWaypointQueue((prev) => [...prev, pose]);
        toast.info(`Waypoint ${idx + 1} added`);
      }
    };
  }, []);

  const activateMode = useCallback(
    (m) => {
      if (!window.NAV2D) return;
      window.NAV2D.arePointsSettable = true;
      installCallback();
      setMode(m);
    },
    [installCallback],
  );

  // Re-install callback whenever mode changes so the closure always has the right mode
  useEffect(() => {
    if (modeRef.current !== null) installCallback();
  }, [mode, installCallback]);

  const cancelGoal = useCallback(() => {
    if (!cancelClient.current) return;
    cancelClient.current.callService(
      new window.ROSLIB.ServiceRequest({
        goal_info: {
          goal_id: { uuid: new Array(16).fill(0) },
          stamp: { sec: 0, nanosec: 0 },
        },
      }),
      () => toast.info("Navigation canceled"),
      (err) => console.warn("Cancel failed:", err),
    );
    deactivateMode();
  }, [deactivateMode]);

  // Same Stop (software) as the status bar: engage the platform stop lock,
  // cancel every active Nav2 and docking goal, abort programs and missions.
  const emergencyStop = useCallback(() => {
    softwareStop(ros, "map page");
    toast.warn("Stop (software) sent");
  }, [ros]);

  // The waypoint queue is a UI-side run: Stop (software), a locked or
  // unknown stop lock, or a disconnect ends it (goals are cancelled by the
  // stop itself; the queue must not send the next one).
  useEffect(
    () =>
      subscribeAbort(() => {
        if (!queueExecutingRef.current) return;
        queueExecutingRef.current = false;
        setQueueExecuting(false);
      }),
    [],
  );

  // Goal, pose and waypoint modes are armed gestures: Stop (software) from
  // anywhere and a lost link both leave them.
  useEffect(() => subscribeAbort(() => deactivateMode()), [deactivateMode]);
  useEffect(() => {
    if (linkStatus !== "connected") deactivateMode();
  }, [linkStatus, deactivateMode]);

  const sendHome = useCallback(() => {
    sendManualGoal(
      {
        position: { x: 0, y: 0, z: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
      () => toast.info("Navigating to home position (0, 0) m"),
    );
  }, []);

  const executeQueue = useCallback(() => {
    if (!waypointQueueRef.current.length) return;
    const blocked = navGoalBlockedReason();
    if (blocked) {
      toast.warn(`Queue not started: ${blocked}`);
      return;
    }
    queueIdxRef.current = 0;
    queueExecutingRef.current = true;
    setQueueExecuting(true);
    publishGoal(waypointQueueRef.current[0]);
    toast.info(`Executing ${waypointQueueRef.current.length} waypoints`);
  }, []);

  const stopQueue = useCallback(() => {
    queueExecutingRef.current = false;
    setQueueExecuting(false);
    cancelGoal();
  }, [cancelGoal]);

  // Cleanup on unmount
  useEffect(() => {
    return () => {
      if (window.NAV2D) {
        window.NAV2D.arePointsSettable = false;
        window.NAV2D._poseCallback = null;
      }
    };
  }, []);

  const modeBtn = (label, shortLabel, m, activeLabel, shortActiveLabel, disabledReason = "") => {
    const active = mode === m;
    return (
      <button
        onClick={() => (active ? deactivateMode() : activateMode(m))}
        disabled={Boolean(disabledReason) && !active}
        title={disabledReason || undefined}
        className={`flex-1 disabled:cursor-not-allowed disabled:opacity-40 rounded-xl border px-2 py-3 font-[RobotoMono] text-[10px] font-semibold transition-colors sm:px-3 sm:text-sm ${
          active
            ? "border-themeBlue bg-themeBlue text-white"
            : "border-borderSubtle bg-bgCard text-themeBlue hover:border-themeBlue"
        }`}
      >
        <span className="sm:hidden">
          {active ? shortActiveLabel : shortLabel}
        </span>
        <span className="hidden sm:inline">{active ? activeLabel : label}</span>
      </button>
    );
  };

  return (
    <>
      <ToastContainer position="bottom-right" theme="dark" />

      <div className="flex min-h-[calc(100vh-145px)] flex-col gap-2 py-2 sm:py-3">
        <SystemAlerts />
        <NavStatus onCancelGoal={cancelGoal} />
        <LocalizationStatus onSetPoseMode={() => activateMode("pose")} />
        <MapLayers />

        {/* Map + Camera */}
        <section className="flex flex-col gap-3 xl:flex-row">
          <div
            className="h-[360px] w-full sm:h-[460px] xl:h-[480px] xl:w-[58%]"
            data-tour="map-canvas"
          >
            <Map
              ref={mapRef}
              onContextGoal={sendGoalAt}
              onContextSavePose={saveWaypointAt}
              onContextSetPose={setInitialPoseAt}
            />
          </div>
          <div className="h-[300px] w-full sm:h-[360px] xl:h-[480px] xl:w-[42%]">
            <Camera />
          </div>
        </section>

        {/* Controls row */}
        <section className="flex w-full shrink-0 flex-col gap-3">
          {/* Manual drive: joystick + Stop (software), max speed, live telemetry, docking, saved waypoints */}
          <div
            className="flex w-full flex-wrap gap-3"
            data-tour="manual-drive"
          >
            <div className="dashboard-card flex w-full shrink-0 flex-col items-center justify-center gap-2 p-2 sm:w-[140px]">
              <p className="font-[RobotoMono] text-xs uppercase tracking-wider text-themeTextGray">
                Manual
              </p>
              <Joystick maxSpeed={maxSpeed} compact />
              <p className="text-center text-[10px] text-themeTextGray">
                Platform settings may prevent reverse drive.
              </p>
              <button
                onClick={emergencyStop}
                title="Stop (software): engages the platform stop lock and cancels active goals. This is not the hardwired E-stop."
                className="mt-1 shrink-0 rounded-lg border-2 border-statusRed bg-statusRed/10 px-2 py-1 font-[RobotoMono] text-[10px] font-bold leading-none text-statusRed transition-colors hover:bg-statusRed hover:text-white"
              >
                Stop (software)
              </button>
            </div>

            <div className="dashboard-card flex w-full shrink-0 flex-col justify-center gap-2 p-3 font-[RobotoMono] sm:w-[190px]">
              <div className="flex items-center justify-between">
                <p className="text-xs uppercase tracking-wider text-themeTextGray">
                  Max Speed
                </p>
                <span className="text-sm font-semibold text-themeBlue">
                  {maxSpeed.toFixed(2)} m/s
                </span>
              </div>
              <input
                type="range"
                min={0.05}
                max={0.5}
                step={0.05}
                value={maxSpeed}
                onChange={(e) => setMaxSpeed(parseFloat(e.target.value))}
                className="w-full accent-themeBlue"
              />
              <div className="flex justify-between text-[10px] text-themeTextGray opacity-60">
                <span>0.05</span>
                <span>0.5 m/s</span>
              </div>
            </div>

            <SpeedPresets value={maxSpeed} onApply={setMaxSpeed} />

            <div className="w-full shrink-0 sm:w-[380px]">
              <RobotState compact />
            </div>

            <div className="dashboard-card w-full shrink-0 p-3 sm:w-[260px]">
              <DockingControl compact />
            </div>

            <div className="min-w-[280px] flex-1">
              <WaypointLibrary
                waypoints={waypoints}
                onAdd={saveWaypointAt}
                onGo={goToWaypoint}
                onRemove={removeWaypoint}
              />
            </div>

          </div>

          {/* Mode buttons + queue */}
          <div className="flex min-w-0 flex-1 flex-col gap-2" data-tour="map-actions">
            <div className="flex gap-2">
              {modeBtn(
                "○ Send Goal",
                "Goal",
                "goal",
                "● Click to Send Goal",
                "● Goal",
                goalBlockedReason,
              )}
              {modeBtn(
                "⊕ Correct Robot's Position",
                "Fix Position",
                "pose",
                "● Click to Correct Position",
                "● Fixing",
              )}
              {modeBtn(
                "＋ Add Waypoint",
                "Waypoint",
                "waypoint",
                "● Adding Waypoints",
                "● Adding",
              )}
              <button
                onClick={sendHome}
                disabled={Boolean(goalBlockedReason)}
                title={goalBlockedReason || "Navigate to (0, 0)"}
                className="flex-1 disabled:cursor-not-allowed disabled:opacity-40 rounded-xl border border-borderSubtle bg-bgCard px-2 py-3 font-[RobotoMono] text-[10px] font-semibold text-textWhiteHover transition-colors hover:border-themeBlue hover:text-themeBlue sm:px-3 sm:text-sm"
              >
                <span className="sm:hidden">Home</span>
                <span className="hidden sm:inline">⌂ Go Home</span>
              </button>
            </div>

            {goalBlockedReason && (
              <p
                role="status"
                data-testid="nav-goals-disabled"
                className="px-1 font-[RobotoMono] text-xs leading-5 text-statusYellow"
              >
                Navigation goals are disabled: {goalBlockedReason}.
              </p>
            )}

            <p className="px-1 font-[RobotoMono] text-xs leading-5 text-themeTextGray">
              {mode === "goal" &&
                "Click map to navigate. Drag before releasing to set heading."}
              {mode === "pose" &&
                "Click the map to tell the robot where it currently is. Drag to set heading. One-shot."}
              {mode === "waypoint" &&
                "Each click adds a waypoint. Drag to set heading. Execute all below."}
              {!mode && "Select a mode above to interact with the map."}
            </p>

            {waypointQueue.length > 0 && (
              <div className="dashboard-card p-3 font-[RobotoMono]">
                <div className="mb-2 flex items-center justify-between">
                  <p className="text-xs uppercase tracking-wider text-themeTextGray">
                    Waypoint Queue ({waypointQueue.length})
                  </p>
                  <button
                    onClick={() => {
                      setWaypointQueue([]);
                      stopQueue();
                    }}
                    className="text-xs text-statusRed hover:underline"
                  >
                    Clear
                  </button>
                </div>
                <div className="mb-3 flex flex-wrap gap-1.5">
                  {waypointQueue.map((wp, i) => (
                    <span
                      key={i}
                      className={`rounded border px-2 py-0.5 text-xs ${
                        queueExecuting && i === queueIdxRef.current
                          ? "border-themeBlue bg-themeBlue/20 text-themeBlue"
                          : "border-borderSubtle text-themeTextGray"
                      }`}
                    >
                      {i + 1}: ({wp.position.x.toFixed(1)},{" "}
                      {wp.position.y.toFixed(1)}) m
                    </span>
                  ))}
                </div>
                {queueExecuting ? (
                  <button
                    onClick={stopQueue}
                    className="w-full rounded-lg border border-statusRed bg-bgCard py-1.5 text-xs font-semibold text-statusRed transition-colors hover:bg-statusRed hover:text-white"
                  >
                    Stop Queue
                  </button>
                ) : (
                  <button
                    onClick={executeQueue}
                    disabled={Boolean(goalBlockedReason)}
                    title={goalBlockedReason || "Send the queued waypoints one by one"}
                    className="w-full disabled:cursor-not-allowed disabled:opacity-40 rounded-lg border border-themeBlue bg-themeBlue/10 py-1.5 text-xs font-semibold text-themeBlue transition-colors hover:bg-themeBlue hover:text-white"
                  >
                    Execute Queue
                  </button>
                )}
              </div>
            )}
          </div>
        </section>
      </div>
    </>
  );
};

export default MapPage;
