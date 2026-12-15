import React, { useState } from "react";

import Camera from "../components/Camera";
import RobotScenePanel from "../features/robotDescription/components/RobotScenePanel";
import { DashboardCard, SectionHeader, StatusBadge } from "../shared/ui/Dashboard";

/**
 * Upper Body page (RC2-U05a).
 *
 * Monitor is read-only: the twin, the cameras, and cards that say what they will
 * bind to. Operate is off until the ArmStatus and manipulation contracts are
 * accepted — RC.2's plan allows a read-only ship rather than a page that looks
 * live while its data is not.
 *
 * The cards deliberately show UNKNOWN rather than a zero or a last-known value:
 * a panel that keeps the last good reading after a stream stops is one of the
 * named traps for this release.
 */

const PENDING_CONTRACTS = {
  arms: "ArmStatus contract not accepted yet (openamr-interfaces, RC.2 open item 34)",
  lift: "Lift state contract not accepted yet (CTL-017 permit contract, RC.2 open item 10)",
  manipulation: "Manipulation API not accepted yet - Operate stays off until it is",
};

const Card = ({ title, state, detail }) => (
  <DashboardCard>
    <div className="flex items-start justify-between gap-3">
      <div className="min-w-0">
        <h3 className="text-sm font-medium text-foreground">{title}</h3>
        <p className="mt-1 text-xs leading-relaxed text-muted-foreground">{detail}</p>
      </div>
      <StatusBadge status="unknown" label={state} />
    </div>
  </DashboardCard>
);

const TABS = [
  { id: "monitor", label: "Monitor" },
  { id: "operate", label: "Operate" },
];

const UpperBodyPage = () => {
  const [tab, setTab] = useState("monitor");

  return (
    <div className="flex h-full min-h-0 flex-col gap-4">
      <SectionHeader
        eyebrow="Digital twin"
        title="Upper Body"
        description="Arms and lift. Monitor is read-only; Operate needs the ArmStatus and manipulation contracts."
      />

      <div role="tablist" aria-label="Upper Body views" className="flex gap-1 rounded-lg border border-border p-1">
        {TABS.map(({ id, label }) => (
          <button
            key={id}
            type="button"
            role="tab"
            id={`upper-body-tab-${id}`}
            aria-selected={tab === id}
            aria-controls={`upper-body-panel-${id}`}
            onClick={() => setTab(id)}
            className={
              tab === id
                ? "rounded-md bg-accent px-3 py-1.5 text-sm text-foreground"
                : "rounded-md px-3 py-1.5 text-sm text-muted-foreground hover:text-foreground"
            }
          >
            {label}
          </button>
        ))}
      </div>

      <div
        role="tabpanel"
        id="upper-body-panel-monitor"
        aria-labelledby="upper-body-tab-monitor"
        hidden={tab !== "monitor"}
        className="grid min-h-0 flex-1 gap-4 xl:grid-cols-[minmax(0,2fr)_minmax(0,1fr)]"
      >
        <div className="min-h-[420px]">
          <RobotScenePanel mode="live" className="h-full" />
        </div>

        <div className="flex min-w-0 flex-col gap-4">
          <div className="overflow-hidden rounded-lg border border-border">
            <Camera />
          </div>

          <Card
            title="Arms"
            state="UNKNOWN"
            detail={PENDING_CONTRACTS.arms}
          />

          <Card
            title="Lift"
            state="UNKNOWN"
            detail={PENDING_CONTRACTS.lift}
          />
        </div>
      </div>

      <div
        role="tabpanel"
        id="upper-body-panel-operate"
        aria-labelledby="upper-body-tab-operate"
        hidden={tab !== "operate"}
      >
        <DashboardCard>
          <h3 className="text-sm font-medium text-foreground">Operate is off</h3>
          <p className="mt-1 max-w-2xl text-xs leading-relaxed text-muted-foreground">
            {PENDING_CONTRACTS.manipulation}. Named operations will run against the manipulation
            API in the simulation profile only, with Cancel always visible, and a reconnect will
            clear the operation rather than replay it.
          </p>
        </DashboardCard>
      </div>
    </div>
  );
};

export default UpperBodyPage;
