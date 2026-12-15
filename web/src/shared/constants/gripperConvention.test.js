import { GRIPPER_OPEN, GRIPPER_CLOSED } from "./gripperConvention";

test("uses the corrected per-side open and closed named states", () => {
  expect(GRIPPER_OPEN).toEqual({ left: 0.7854, right: -0.7854 });
  expect(GRIPPER_CLOSED).toEqual({ left: 0, right: 0 });
});
