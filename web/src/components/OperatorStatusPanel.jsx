import React from "react";
import { useReporting } from "../shared/reporting/reportingSource";

const OPERATOR_ROWS = new Set(["Software stop lock", "Navigation", "Battery", "Diagnostics"]);

export default function OperatorStatusPanel() {
  const view = useReporting();

  return (
    <section aria-label="Operator status" className="mb-3 rounded-lg border border-borderSubtle bg-bgCard p-3 text-xs">
      {view ? (
        <>
          <div className="flex flex-wrap items-baseline gap-x-3 gap-y-1">
            <strong className="text-sm">{view.display}</strong>
            <span>{view.reason}</span>
          </div>
          <dl className="mt-2 grid gap-2 sm:grid-cols-2">
            {view.rows.filter(({ label }) => OPERATOR_ROWS.has(label)).map(({ label, value, freshness }) => (
              <div key={label} className="flex flex-wrap gap-x-2">
                <dt className="text-themeTextGray">{label}</dt>
                <dd>{value}{freshness ? ` (${freshness})` : ""}</dd>
              </div>
            ))}
            {view.task ? (
              <div className="flex flex-wrap gap-x-2">
                <dt className="text-themeTextGray">Task</dt>
                <dd>{view.task.label}{view.task.step ? `, ${view.task.step}` : ""}</dd>
              </div>
            ) : null}
          </dl>
        </>
      ) : <p>Waiting for status</p>}
    </section>
  );
}
