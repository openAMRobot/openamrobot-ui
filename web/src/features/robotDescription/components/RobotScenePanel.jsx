import React, { useEffect, useMemo, useState } from "react";

import { useRos } from "../../../app/App";
import { EmptyState, LoadingSkeleton } from "../../../shared/ui/Dashboard";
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

  const { values: jointValues } = useJointStates({ mode, ros, jointNames });

  useEffect(() => {
    if (robot && setJointValues && jointValues && Object.keys(jointValues).length) {
      setJointValues(jointValues);
    }
  }, [robot, setJointValues, jointValues]);

  if (manifestError) {
    return (
      <EmptyState
        title="Robot model unavailable"
        description={`The description manifest could not be read: ${manifestError}`}
      />
    );
  }

  if (!manifest) {
    return (
      <div className={`flex min-h-[420px] items-center justify-center ${className}`}>
        <LoadingSkeleton className="w-64" lines={3} />
      </div>
    );
  }

  return (
    <div className={className}>
      <RobotModelViewer
        containerRef={containerRef}
        status={status}
        resetView={resetView}
        fitToScreen={fitToScreen}
        toggleFullscreen={toggleFullscreen}
        isFullscreen={isFullscreen}
      />
    </div>
  );
};

export default RobotScenePanel;
