import { AppConfig } from "../constants";
import { subscribeAbort } from "../motion/abortBus";

/**
 * A fresh stop-lock read for a goal the operator confirmed in a dialog.
 *
 * window.confirm freezes the page. While it is open no /safety/stop_lock
 * sample is handled, so the motion gate still holds the state from before
 * the dialog: a goal published straight after "OK" would go out on that old
 * state, even if Stop (software) was pressed on another client meanwhile.
 *
 * This waits SETTLE_MS after the dialog closes and listens to the lock topic
 * on its own subscription:
 * - any sample with data true (engaged) during the wait refuses the goal.
 *   The samples buffered during the freeze arrive first, so an engage that
 *   happened while the dialog was open is seen here even if it was released
 *   again;
 * - the latest sample must be released and must have arrived after
 *   FRESH_AFTER_MS, when the buffered backlog has drained and the samples are
 *   the stop gate's live 20 Hz republish;
 * - Stop (software), a disconnect or an engaged lock on the abort bus during
 *   the wait refuse the goal. "Stop lock state unknown" from the gate does
 *   not: it is what the gate reports after any long freeze, and the fresh
 *   samples above decide instead.
 *
 * onResult receives { ok: true } or { ok: false, reason }. The caller still
 * goes through publishGoal(), which applies navGoalBlockedReason() and the
 * map bounds again at that moment. Returns a cancel function.
 */
export const SETTLE_MS = 500;
export const FRESH_AFTER_MS = 250;

export const awaitConfirmedRelease = ({
  ros,
  ROSLIB = window.ROSLIB,
  now = () => Date.now(),
  onResult,
}) => {
  if (!ros || !ROSLIB) {
    onResult({ ok: false, reason: "rosbridge disconnected" });
    return () => {};
  }

  const startedMs = now();
  let sawEngaged = false;
  let latest = null; // { value, atMs }
  let done = false;

  const topic = new ROSLIB.Topic({
    ros,
    name: AppConfig.STOP_LOCK_TOPIC,
    messageType: "std_msgs/Bool",
    queue_length: 1,
  });
  const onSample = (msg) => {
    if (done || typeof msg?.data !== "boolean") return;
    if (msg.data) sawEngaged = true;
    latest = { value: msg.data, atMs: now() };
  };

  let unsubscribeAbort = () => {};
  let timer = null;
  const finish = (result) => {
    if (done) return;
    done = true;
    clearTimeout(timer);
    unsubscribeAbort();
    topic.unsubscribe(onSample);
    onResult(result);
  };

  topic.subscribe(onSample);
  unsubscribeAbort = subscribeAbort((reason) => {
    if (reason === "Stop lock state unknown") return;
    finish({ ok: false, reason: reason || "Stopped (software)" });
  });

  timer = setTimeout(() => {
    if (sawEngaged) {
      finish({ ok: false, reason: "the stop lock was engaged while the question was open" });
    } else if (!latest || latest.value !== false || latest.atMs - startedMs < FRESH_AFTER_MS) {
      finish({ ok: false, reason: "stop state not confirmed after the question" });
    } else {
      finish({ ok: true });
    }
  }, SETTLE_MS);

  return () => finish({ ok: false, reason: "cancelled" });
};
