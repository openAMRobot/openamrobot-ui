# Proposed gripper convention

| Named state | Left in radians | Right in radians |
| --- | ---: | ---: |
| Open | +0.7854 | -0.7854 |
| Closed | 0 | 0 |

[Upperbody #66](https://github.com/openAMRobot/openamr-upperbody-sw/pull/66)
corrected the MoveIt named states. The far end of each hand's range is open.
The UI convention lives in `web/src/shared/constants/gripperConvention.js`.
Future UI operations and newly recorded episodes should use the named states
and identify the side explicitly. Preserve raw joint values separately and
retain the producer convention when interpreting older recordings.
Measured positions between the named states remain positional telemetry.

This proposal establishes labels and reference positions. Runtime command and
ownership bindings follow the accepted manipulation contract.
