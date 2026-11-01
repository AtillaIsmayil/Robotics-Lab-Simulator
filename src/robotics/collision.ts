import type { JointVector, Obstacle, Vec3 } from "./types";
import { dot3, length3, lerpJoints, sub3 } from "./math";
import { forwardKinematics, MODEL } from "./model";

export const WORKSPACE = { x: [-2.25, 2.25] as const, y: [0.035, 2.35] as const, z: [-2.0, 2.0] as const };
export type CollisionReport = { collision: boolean; minimumClearance: number; source?: string; linkIndex?: number };

const pointSegmentDistance = (p: Vec3, a: Vec3, b: Vec3) => {
  const ab = sub3(b, a); const denom = dot3(ab, ab);
  const t = denom < 1e-12 ? 0 : Math.max(0, Math.min(1, dot3(sub3(p, a), ab) / denom));
  return length3(sub3(p, [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t]));
};
export const pointBoxDistance = (p: Vec3, center: Vec3, size: Vec3) => {
  const dx = Math.max(Math.abs(p[0] - center[0]) - size[0] / 2, 0);
  const dy = Math.max(Math.abs(p[1] - center[1]) - size[1] / 2, 0);
  const dz = Math.max(Math.abs(p[2] - center[2]) - size[2] / 2, 0);
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
};
function segmentBoxDistance(a: Vec3, b: Vec3, center: Vec3, size: Vec3) {
  // Distance to an AABB is convex along a line segment; ternary search finds its minimum.
  let left = 0, right = 1;
  for (let i = 0; i < 36; i++) {
    const t1 = left + (right - left) / 3, t2 = right - (right - left) / 3;
    const p1: Vec3 = [a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1, a[2] + (b[2] - a[2]) * t1];
    const p2: Vec3 = [a[0] + (b[0] - a[0]) * t2, a[1] + (b[1] - a[1]) * t2, a[2] + (b[2] - a[2]) * t2];
    if (pointBoxDistance(p1, center, size) <= pointBoxDistance(p2, center, size)) right = t2; else left = t1;
  }
  const t = (left + right) / 2;
  return pointBoxDistance([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t], center, size);
}

export function checkConfiguration(q: JointVector, obstacles: Obstacle[]): CollisionReport {
  const points = forwardKinematics(q).joints;
  let minimumClearance = Infinity;
  let collision = false, source: string | undefined, linkIndex: number | undefined;
  for (let i = 0; i < points.length - 1; i++) {
    const a = points[i], b = points[i + 1], radius = MODEL.linkRadii[Math.min(i, MODEL.linkRadii.length - 1)];
    const bounds = [WORKSPACE.x, WORKSPACE.y, WORKSPACE.z] as const;
    for (let k = 0; k < 3; k++) {
      const lo = Math.min(a[k], b[k]) - bounds[k][0], hi = bounds[k][1] - Math.max(a[k], b[k]);
      const c = Math.min(lo, hi) - radius;
      if (c < minimumClearance) minimumClearance = c;
      if (c < 0) { collision = true; source = "workspace boundary"; linkIndex = i; }
    }
    for (const obstacle of obstacles) {
      const d = obstacle.kind === "sphere"
        ? pointSegmentDistance(obstacle.position, a, b) - (obstacle.radius ?? 0.15) - radius
        : segmentBoxDistance(a, b, obstacle.position, obstacle.size ?? [0.25, 0.25, 0.25]) - radius;
      if (d < minimumClearance) minimumClearance = d;
      if (d < 0) { collision = true; source = obstacle.label; linkIndex = i; }
    }
  }
  return { collision, minimumClearance: Number.isFinite(minimumClearance) ? minimumClearance : 0, source, linkIndex };
}

export function checkObjectSphere(position: Vec3, radius: number, obstacles: Obstacle[]): CollisionReport {
  let minimumClearance = Infinity;
  let source: string | undefined;
  for (const obstacle of obstacles) {
    const d = obstacle.kind === "sphere"
      ? length3(sub3(position, obstacle.position)) - radius - (obstacle.radius ?? 0.15)
      : pointBoxDistance(position, obstacle.position, obstacle.size ?? [0.25, 0.25, 0.25]) - radius;
    if (d < minimumClearance) minimumClearance = d;
    if (d < 0) source = obstacle.label;
  }
  const bounds = [WORKSPACE.x, WORKSPACE.y, WORKSPACE.z] as const;
  for (let i = 0; i < 3; i++) {
    const clearance = Math.min(position[i] - radius - bounds[i][0], bounds[i][1] - position[i] - radius);
    minimumClearance = Math.min(minimumClearance, clearance);
    if (clearance < 0) source = "workspace boundary";
  }
  return { collision: !!source, minimumClearance: Number.isFinite(minimumClearance) ? minimumClearance : 0, source };
}

export function checkObjectAgainstBoxes(position: Vec3, radius: number, boxes: Array<{ label: string; position: Vec3; size: Vec3 }>): CollisionReport {
  let minimumClearance = Infinity, source: string | undefined;
  for (const box of boxes) {
    const clearance = pointBoxDistance(position, box.position, box.size) - radius;
    minimumClearance = Math.min(minimumClearance, clearance);
    if (clearance < 0) source = box.label;
  }
  return { collision: !!source, minimumClearance: Number.isFinite(minimumClearance) ? minimumClearance : 0, source };
}

export function verifyPath(configurations: JointVector[], obstacles: Obstacle[], jointStep = 0.075): CollisionReport {
  if (!configurations.length) return { collision: true, minimumClearance: 0, source: "empty trajectory" };
  let minimumClearance = Infinity;
  for (let p = 0; p < configurations.length; p++) {
    const report = checkConfiguration(configurations[p], obstacles);
    minimumClearance = Math.min(minimumClearance, report.minimumClearance);
    if (report.collision) return { ...report, minimumClearance };
    if (p === 0) continue;
    const a = configurations[p - 1], b = configurations[p];
    const distance = Math.sqrt(a.reduce((sum, v, i) => sum + (b[i] - v) ** 2, 0));
    const n = Math.max(1, Math.ceil(distance / jointStep));
    for (let i = 1; i < n; i++) {
      const q = lerpJoints(a, b, i / n);
      const sample = checkConfiguration(q, obstacles);
      minimumClearance = Math.min(minimumClearance, sample.minimumClearance);
      if (sample.collision) return { ...sample, minimumClearance };
    }
  }
  return { collision: false, minimumClearance };
}
