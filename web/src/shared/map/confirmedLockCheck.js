import { AppConfig } from "../constants";
import { subscribeAbort } from "../motion/abortBus";

/**
 * Additional post-confirmation observation, not proof of source freshness:
 * /safety/stop_lock has no timestamp. The in-page question keeps the normal
 * subscription processing throughout. Never ignore an abort, including unknown.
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
    finish({ ok: false, reason: reason || "Stopped (software)" });
  });

  timer = setTimeout(() => {
    if (sawEngaged) {
      finish({ ok: false, reason: "stop lock engaged during confirmation" });
    } else if (!latest || latest.value !== false || latest.atMs - startedMs < FRESH_AFTER_MS) {
      finish({ ok: false, reason: "stop state not confirmed after the question" });
    } else {
      finish({ ok: true });
    }
  }, SETTLE_MS);

  return () => finish({ ok: false, reason: "cancelled" });
};