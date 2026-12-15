import React from "react";

import { DashboardCard, EmptyState } from "../../../shared/ui/Dashboard";
import Button from "../../../shared/ui/Button";
import { jointRange, jointPositionText } from "../jointPresentation";

const JointSliderPanel = ({ robot, jointValues, onSetJointValue, onReset, mode, selected, onSelect }) => {
  const readOnly = mode === "live";
  const movableJoints = robot ? Object.values(robot.joints).filter((j) => j.jointType !== "fixed") : [];

  return (
    <DashboardCard className="flex h-full min-h-0 flex-col p-3">
      <div className="flex flex-none items-center justify-between gap-2">
        <p className="font-[RobotoMono] text-[11px] font-bold uppercase tracking-[0.14em] text-themeBlue">
          Joint controls
        </p>
      </div>

      {!robot ? (
        <EmptyState className="min-h-[100px] px-0" title="No model loaded" description="Waiting for the robot description." />
      ) : movableJoints.length === 0 ? (
        <EmptyState className="min-h-[100px] px-0" title="No movable joints" description="Every joint in this model is fixed." />
      ) : (
        <>
          <div className="mt-2 flex-none">
            <Button type={readOnly ? "disabled" : undefined} onBtnClick={onReset}>
              Reset local pose
            </Button>
          </div>
          {readOnly ? (
            <p className="mt-1.5 flex-none text-[11px] text-statusYellow">
              Live Mode — sliders show telemetry only, see the mode banner above.
            </p>
          ) : null}

          <div className="mt-3 min-h-0 flex-1 space-y-3 overflow-y-auto">
            {movableJoints.map((joint) => {
              const name = joint.urdfName || joint.name;
              const value = jointValues[name] ?? (readOnly ? undefined : 0);
              const isContinuous = joint.jointType === "continuous";
              const range = jointRange(joint);
              const min = range?.lower, max = range?.upper;
              const finiteValue = typeof value === "number" && Number.isFinite(value);
              const outside = !isContinuous && finiteValue && range && (value < min || value > max);
              const isSelected = selected?.kind === "joint" && selected.name === name;

              return (
                <div
                  key={name}
                  className={`cursor-pointer rounded-lg p-2 transition-colors ${
                    isSelected ? "bg-themeBlue/10 ring-1 ring-themeBlue/30" : "hover:bg-bgCard/60"
                  }`}
                  onClick={() => onSelect?.(name, "joint")}
                >
                  <div className="flex items-center justify-between gap-2 text-[12px]">
                    <span className="truncate font-medium text-textWhiteHover">{name}</span>
                    {/* The reading itself: measured in Live Mode, the local slider position in
                        Description Mode. The limit labels below are separate elements. */}
                    <span
                      data-testid={`joint-value-${name}`}
                      data-value-source={readOnly ? "measured" : "local"}
                      className="flex-none font-[RobotoMono] text-[11px] text-themeTextGray"
                    >
                      {readOnly && !finiteValue ? "UNKNOWN" : jointPositionText(joint.jointType, value)}
                    </span>
                  </div>
                  <input
                    aria-label={`${name} local visualization`}
                    type="range"
                    min={min}
                    max={max}
                    step={0.001}
                    value={finiteValue ? value : min ?? 0}
                    disabled={readOnly || !range}
                    onClick={(e) => e.stopPropagation()}
                    onChange={(e) => {
                      const next = Number(e.target.value);
                      if (!readOnly && range && Number.isFinite(next)) onSetJointValue(name, Math.min(max, Math.max(min, next)));
                    }}
                    className="mt-1 w-full accent-themeBlue disabled:opacity-50"
                  />
                  <div className="flex justify-between text-[10px] text-themeTextGray/60">
                    <span>{range ? jointPositionText(joint.jointType, min) : "Limits unavailable"}</span>
                    <span>{isContinuous ? "continuous (display window)" : "URDF limits"}</span>
                    <span>{range ? jointPositionText(joint.jointType, max) : ""}</span>
                  </div>
                  {outside ? <p className="text-xs text-statusYellow">Reported value outside model limits; raw value retained above.</p> : null}
                </div>
              );
            })}
          </div>
        </>
      )}
    </DashboardCard>
  );
};

export default JointSliderPanel;
