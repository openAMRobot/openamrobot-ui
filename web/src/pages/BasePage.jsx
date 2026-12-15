import React from "react";

import { useT } from "../shared/i18n/i18n";
import { LIVE, UNKNOWN_TEXT, deriveBaseView, initialBaseState } from "../shared/base/baseStatusAdapter";
import { DashboardCard, SectionHeader, StatusBadge } from "../shared/ui/Dashboard";

/**
 * Base page: read-only view of the base controller status.
 *
 * It sends nothing: no command, service call or action. The message it shows
 * is the PROPOSED I8 BaseStatus (openamrobot-interfaces draft PR #38), which is
 * not accepted yet, so the page says so. Anything that is not fresh and valid
 * shows Unknown, never zero and never the last good value. It reports what the
 * controller says. It is not a safety display and not proof of any safe state.
 *
 * Not connected yet: the /base/status subscription and its rosbridge allowlist
 * entry wait for the owner to accept the contract. Until then the page always
 * renders the no-data state.
 */

const TONE = {
  [LIVE.FRESH]: "healthy",
  [LIVE.AWAITING]: "unknown",
  [LIVE.NO_DATA]: "unknown",
  [LIVE.STALE]: "warning",
  [LIVE.UNSUPPORTED]: "error",
  [LIVE.MALFORMED]: "error",
};

const Row = ({ label, value, testId }) => (
  <div className="flex justify-between gap-4 border-b border-borderSubtle py-1.5 text-sm last:border-b-0">
    <span className="text-themeTextGray">{label}</span>
    <span className="text-right font-[RobotoMono] text-textWhiteHover" data-testid={testId}>
      {value}
    </span>
  </div>
);

const Card = ({ title, note, children, testId }) => (
  <DashboardCard className="p-4" data-testid={testId}>
    <p className="mb-2 font-[RobotoMono] text-xs uppercase tracking-wider text-themeTextGray">{title}</p>
    {note && <p className="mb-2 text-xs text-themeTextGray">{note}</p>}
    {children}
  </DashboardCard>
);

const liveDetail = (view, t) => {
  if (view.live === LIVE.STALE && view.ageSeconds !== null) {
    return `${t("Last message")} ${view.ageSeconds.toFixed(1)} ${t("s ago; values are unknown")}`;
  }
  if (view.live === LIVE.AWAITING) return t("A retained message was received; waiting for a live one");
  if (view.live === LIVE.NO_DATA) return t("No base status received");
  if (view.problems.length) return view.problems.join("; ");
  return "";
};

export const BaseView = ({ view, connected }) => {
  const { t } = useT();
  return (
    <div className="sectionHeight space-y-5 py-4 sm:space-y-6 sm:py-6" data-testid="base-page">
      <SectionHeader
        eyebrow={t("Base controller")}
        title={t("Base")}
        description={t("Read-only status from the base controller. It sends no command.")}
      />

      <DashboardCard className="border border-statusYellow/30 bg-statusYellow/10 p-3" data-testid="base-proposed-banner">
        <p className="text-sm text-textWhiteHover">
          {t("Proposed contract (I8 BaseStatus). Not accepted yet, so names and values can change.")}
          {!connected && ` ${t("This page is not connected to /base/status yet.")}`}
        </p>
      </DashboardCard>

      <div className="flex flex-wrap items-center gap-3" data-testid="base-live">
        <StatusBadge status={TONE[view.live] || "unknown"} label={t(view.live)} />
        <span className="text-sm text-themeTextGray" data-testid="base-live-detail">
          {liveDetail(view, t)}
        </span>
        {view.known && view.gaps > 0 && (
          <span className="text-sm text-statusYellow" data-testid="base-gaps">
            {t("Sequence gaps")}: {view.gaps}
          </span>
        )}
      </div>

      {!view.known ? (
        <DashboardCard className="p-4" data-testid="base-unknown">
          <p className="text-sm text-themeTextGray">{t(UNKNOWN_TEXT)}</p>
        </DashboardCard>
      ) : (
        <div className="grid gap-4 lg:grid-cols-2 xl:grid-cols-3">
          <Card title={t("Controller")} testId="base-controller">
            <Row label={t("Controller")} value={view.controller.id} />
            <Row label={t("Firmware")} value={view.controller.firmware} />
            <Row label={t("Powered debug build")} value={t(view.controller.poweredDebug)} />
            <Row label={t("Reset cause")} value={t(view.resetCause)} />
          </Card>

          <Card title={t("Operating state")} testId="base-operating">
            <Row label={t("State")} value={t(view.operating.state)} testId="base-state" />
            <Row label={t("Health summary")} value={t(view.operating.health)} />
            <Row label={t("Readiness")} value={t(view.operating.readiness)} />
            <Row label={t("UI stop (software)")} value={t(view.operating.uiStop)} />
            <Row label={t("Host stop")} value={t(view.operating.hostStop)} />
            <Row label={t("Command acceptance")} value={t(view.operating.commandAcceptance)} />
            <Row label={t("Recovery")} value={t(view.operating.recovery)} />
            <Row label={t("Host link")} value={t(view.operating.hostLink)} />
          </Card>

          <Card title={t("Applied command")} testId="base-applied">
            <Row label={t("State")} value={t(view.appliedCommand.state)} />
            <Row
              label={t("Linear (m/s)")}
              value={view.appliedCommand.linear === null ? t(UNKNOWN_TEXT) : view.appliedCommand.linear.toFixed(2)}
            />
            <Row
              label={t("Angular (rad/s)")}
              value={view.appliedCommand.angular === null ? t(UNKNOWN_TEXT) : view.appliedCommand.angular.toFixed(2)}
            />
          </Card>

          <Card
            title={t("Input observations")}
            note={t("Diagnostics only. Not safety evidence and not proof of any contactor state.")}
            testId="base-observations"
          >
            {view.observations.map((o) => (
              <Row key={o.label} label={t(o.label)} value={t(o.value)} />
            ))}
          </Card>

          <Card title={t("Faults")} testId="base-faults">
            <Row label={t("First reason")} value={t(view.firstReason)} />
            <Row label={t("Active reasons")} value={view.reasons.length ? view.reasons.map(t).join(", ") : t("None")} />
            {view.faults.length === 0 && <p className="mt-2 text-sm text-themeTextGray">{t("No faults listed")}</p>}
            {view.faults.map((f) => (
              <Row
                key={f.code}
                label={`${t(f.name)} (${f.code})`}
                value={`${t(f.severity)}, ${t(f.lifecycle)}${f.inhibitsMotion ? `, ${t("inhibits motion")}` : ""}`}
              />
            ))}
            {view.faultListOverflow && (
              <p className="mt-2 text-sm text-statusYellow">{t("Fault list is full; more faults may exist")}</p>
            )}
          </Card>

          <Card
            title={t("Subsystems")}
            note={t("CAN bus health and range values are not part of this message.")}
            testId="base-subsystems"
          >
            {view.subsystems.length === 0 && <p className="text-sm text-themeTextGray">{t(UNKNOWN_TEXT)}</p>}
            {view.subsystems.map((s) => (
              <Row
                key={s.name}
                label={t(s.name)}
                value={`${t(s.state)}${s.faultCode ? ` (${s.faultCode})` : ""}`}
              />
            ))}
          </Card>
        </div>
      )}
    </div>
  );
};

const NO_DATA_VIEW = deriveBaseView(initialBaseState(), 0);

const BasePage = () => <BaseView view={NO_DATA_VIEW} connected={false} />;

export default BasePage;
