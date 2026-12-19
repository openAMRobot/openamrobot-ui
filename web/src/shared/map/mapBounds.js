/**
 * Bounds of the occupancy grid the map page shows, in map-frame metres.
 *
 * The numbers come from the map message (nav_msgs/OccupancyGrid.info): origin
 * is the lower-left corner of cell (0, 0), width and height are cell counts
 * scaled by the resolution. There are no fixed bounds — a goal is inside or
 * outside the grid the map message currently describes.
 *
 * The origin yaw is not read: both maps on the rc.2 platform pin have yaw 0
 * (my_map.yaml, station_alignment_map.yaml), so this box is right there.
 * Refusing a rotated origin (returning null) is a follow-up for main.
 */
export function mapBoundsFromInfo(info) {
  const width = info?.width;
  const height = info?.height;
  const resolution = info?.resolution;
  const originX = info?.origin?.position?.x;
  const originY = info?.origin?.position?.y;
  if (![width, height, resolution, originX, originY].every(Number.isFinite)) return null;
  if (width <= 0 || height <= 0 || resolution <= 0) return null;
  return {
    minX: originX,
    minY: originY,
    maxX: originX + width * resolution,
    maxY: originY + height * resolution,
  };
}

/** A pose is inside when its position is finite and within the bounds, edges included. */
export function isPoseInside(pose, bounds) {
  const x = pose?.position?.x;
  const y = pose?.position?.y;
  if (!bounds || !Number.isFinite(x) || !Number.isFinite(y)) return false;
  return x >= bounds.minX && x <= bounds.maxX && y >= bounds.minY && y <= bounds.maxY;
}

/** True for a bounds object produced by mapBoundsFromInfo (four finite numbers). */
export function hasBounds(bounds) {
  return (
    Boolean(bounds) &&
    Number.isFinite(bounds.minX) &&
    Number.isFinite(bounds.maxX) &&
    Number.isFinite(bounds.minY) &&
    Number.isFinite(bounds.maxY)
  );
}
