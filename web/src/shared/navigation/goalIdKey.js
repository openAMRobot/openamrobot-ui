/**
 * One text key for an action goal id (#131).
 *
 * rosbridge sends a uint8[] field as base64 text in its default JSON
 * encoding, so unique_identifier_msgs/UUID.uuid is a string in the browser,
 * for example "NGNPlmXnQka72ROx8Bcc/Q==". A list or a typed array (tests,
 * CBOR) is joined with "-". Anything else gives undefined, so the caller
 * keeps its own fallback.
 *
 * The key only tells one goal from another on this client. It is not decoded
 * and is never sent to the robot.
 */
export const goalIdKey = (uuid) =>
  typeof uuid === "string" ? uuid : uuid?.join?.("-");
