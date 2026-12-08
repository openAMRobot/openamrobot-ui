import React, { useEffect, useMemo, useRef, useState } from "react";

import { useRos } from "../../../app/App";
import { EmptyState, LoadingSkeleton, StatusBadge } from "../../../shared/ui/Dashboard";
import {
  jointPoseState,
  poseIsCurrent,
  poseLabel,
  useFreshnessNow,
} from "../jointPoseFreshness";
import { fetchRobotDescriptionManifest } from "../api/robotDescriptionApi";
import useJointStates from "../hooks/useJointStates";
import usePlanPath from "../hooks/usePlanPath";
import useRobotPose from "../hooks/useRobotPose";
import useRobotScene from "../three/useRobotScene";
import RobotModelViewer from "./RobotModelViewer";

// Same starting layers as the Robot Description page: the twin, no technical
// overlays. A caller may pass its own set; the panel never mutates it.
const BASE_LAYERS = {
  visual: true,
  collision: false,
  tfAxes: false,
  jointAxes: false,
  linkNames: false,
  jointNames: false,
  centerOfMass: false,
  footprint: false,
};

/**
 * The Robot Description 3D panel (#55), packaged so another page can mount it
 * without copying the scene wiring.
 *
 * Read-only by construction: it renders the URDF the manifest points at and the
 * joint values arriving on `/joint_states`. It publishes nothing, and a joint
 * value it has not received stays absent rather than defaulting to zero — the
 * distinction matters on an operator screen, where "0.0 rad" reads as a real
 * measurement and "no data" does not.
 */
const RobotScenePanel = ({ mode = "live", layers = BASE_LAYERS, className = "" }) => {
  const ros = useRos();
  const [manifest, setManifest] = useState(null);
  const [manifestError, setManifestError] = useState(null);
  const [selected, setSelected] = useState(null);

  useEffect(() => {
    let cancelled = false;
    fetchRobotDescriptionManifest()
      .then((data) => {
        if (!cancelled) setManifest(data);
      })
      .catch((error) => {
        if (!cancelled) setManifestError(error.message);
      });
    return () => {
      cancelled = true;
    };
  }, []);

  const { pose } = useRobotPose({ mode, ros });
  const path = usePlanPath({ mode, ros });

  const handleSelect = (name, kind) => setSelected({ name, kind });

  const {
    containerRef,
    status,
    robot,
    resetView,
    fitToScreen,
    toggleFullscreen,
    isFullscreen,
    setJointValues,
  } = useRobotScene({ manifest, layers, selected, onSelect: handleSelect, pose, path });

  const jointNames = useMemo(
    () =>
      robot
        ? Object.values(robot.joints)
            .filter((joint) => joint.jointType !== "fixed")
            .map((joint) => joint.urdfName || joint.name)
        : [],
    [robot],
  );

  const { values: jointValues, timestamps, sampleJoints, liveConnected, lastUpdateAt } = useJointStates({
    mode,
    ros,
    jointNames,
  });

  // Only a current sample may move the model. The hook no longer seeds zeros, and
  // this gate means a stale or absent stream leaves the pose where it was rather
  // than drawing it as if it were live - the cards and the 3D view have to agree.
  // A ticking clock, so the badge degrades on its own when the stream stops. The
  // message callbacks never fire again in that case, and without this the panel
  // would sit on "Pose live" indefinitely (review, RC2-U05a).
  const poseStateRef = useRef(null);
  const now = useFreshnessNow();
  const poseState = jointPoseState({
    values: jointValues,
    timestamps,
    sampleJoints,
    liveConnected,
    lastUpdateAt,
    expected: jointNames,
    now,
  });

  poseStateRef.current = poseState;

  // Keyed on `values` rather than on the derived object: a new object every render
  // re-ran this on every tick. `values` changes only when a message arrives, which
  // is also the only moment the pose is current.
  useEffect(() => {
    if (!robot || !setJointValues || !jointValues) return;
    if (Object.keys(jointValues).length === 0) return;
    if (!poseIsCurrent(poseStateRef.current?.status)) return;
    setJointValues(jointValues);
  }, [robot, setJointValues, jointValues]);

  // The pose badge is deliberately outside the manifest gates: whether the model
  // is drawn or not, the operator can see that there is no current pose. Hiding
  // it behind a successful model load is how "no data" reads as "fine".
  const poseBadge = (
    <div className="absolute left-3 top-3 z-10">
      <StatusBadge
        status={poseState.status === "live" ? "ok" : poseState.status}
        label={poseLabel(poseState)}
      />
    </div>
  );

  let body;
  if (manifestError) {
    body = (
      <EmptyState
        title="Robot model unavailable"
        description={`The description manifest could not be read: ${manifestError}`}
      />
    );
  } else if (!manifest) {
    body = (
      <div className="flex min-h-[420px] items-center justify-center">
        <LoadingSkeleton className="w-64" lines={3} />
      </div>
    );
  } else {
    body = (
      <RobotModelViewer
        containerRef={containerRef}
        status={status}
        resetView={resetView}
        fitToScreen={fitToScreen}
        toggleFullscreen={toggleFullscreen}
        isFullscreen={isFullscreen}
      />
    );
  }

  return (
    <div className={`relative ${className}`}>
      {poseBadge}
      {/* Outside live/partial, the model keeps its last pose. Dimming it is the
          visual half of the badge: a stale pose drawn at full strength reads as
          current no matter what small text sits in the corner. */}
      <div
        className={
          poseIsCurrent(poseState.status)
            ? "h-full"
            : "h-full opacity-40 transition-opacity duration-300"
        }
        data-pose-current={String(poseIsCurrent(poseState.status))}
      >
        {body}
      </div>
    </div>
  );
};

export default RobotScenePanel;
