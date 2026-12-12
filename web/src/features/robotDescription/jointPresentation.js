// Display-only units and bounds from URDFLoader's parsed joint model.
export function jointRange(joint) {
  if (joint?.jointType === "continuous") return { lower: -Math.PI, upper: Math.PI };
  if (!["prismatic", "revolute"].includes(joint?.jointType)) return null;
  const lower = joint?.limit?.lower, upper = joint?.limit?.upper;
  return Number.isFinite(lower) && Number.isFinite(upper) && upper > lower ? { lower, upper } : null;
}

export function jointPositionText(type, value) {
  if (typeof value !== "number" || !Number.isFinite(value)) return "Unknown";
  return type === "prismatic"
    ? `${value.toFixed(3)} m (${(value * 1000).toFixed(1)} mm)`
    : `${value.toFixed(3)} rad (${(value * 180 / Math.PI).toFixed(1)} deg)`;
}

export function localHome(joint) {
  const range = jointRange(joint);
  return range ? Math.min(range.upper, Math.max(range.lower, 0)) : 0;
}
