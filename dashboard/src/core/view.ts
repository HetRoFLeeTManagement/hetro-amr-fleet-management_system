// 2026-12-13: display rotation of the site. Some maps are recorded slanted (Map 2 "momap": hall walls at -19 deg in the
// ROS map frame); the dashboard shows them square by rotating EVERYTHING it draws by one angle. The rotation is part
// of the ROS <-> dashboard transform (toRosPose/fromRosPose, nav graph, occupancy image), so goals and pose estimates
// sent to ROS stay in true map coordinates. Set from site.json `viewRotationDeg` when the site loads (0 = none).
let rot = 0; // radians, applied in the y-down dashboard frame
let c = 1;
let s = 0;

export function setViewRotationDeg(deg: number) {
  rot = (deg * Math.PI) / 180;
  c = Math.cos(rot);
  s = Math.sin(rot);
}
export const viewRotationDeg = () => (rot * 180) / Math.PI;
export const viewRotationRad = () => rot;

/** y-down (flipped, unrotated) frame -> displayed frame. */
export const rotate = (x: number, y: number) => ({ x: c * x - s * y, y: s * x + c * y });
/** displayed frame -> y-down (flipped, unrotated) frame. */
export const unrotate = (x: number, y: number) => ({ x: c * x + s * y, y: -s * x + c * y });
