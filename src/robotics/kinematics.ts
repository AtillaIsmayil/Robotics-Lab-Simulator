import type { IKResult, JointVector, Pose, Vec3 } from "./types";
import { clampJoints, cross3, length3, orientationErrorVector, scale3, solveLinear, sub3 } from "./math";
import { forwardKinematics, jointOrigins, MODEL } from "./model";

export const POSITION_TOLERANCE = 0.004;
export const ORIENTATION_TOLERANCE = 0.025;

export function geometricJacobian(q: JointVector) {
  const fk = forwardKinematics(q);
  const origins = jointOrigins(q);
  return fk.axes.map((axis, i) => [...cross3(axis, sub3(fk.pose.position, origins[i])), ...axis]);
}

export function inverseKinematics(target: Pose, initial: JointVector, maxIterations = 180): IKResult {
  let q = clampJoints(initial, MODEL.jointLimits);
  let bestQ = [...q] as JointVector;
  let bestPosition = Infinity;
  let bestOrientation = Infinity;
  let lambda = 0.035;
  let iterations = 0;
  for (; iterations < maxIterations; iterations++) {
    const current = forwardKinematics(q).pose;
    const pe = sub3(target.position, current.position);
    const oe = orientationErrorVector(target.orientation, current.orientation);
    const positionError = length3(pe), orientationError = length3(oe);
    const score = positionError + orientationError * 0.22;
    if (score < bestPosition + bestOrientation * 0.22) { bestQ = [...q] as JointVector; bestPosition = positionError; bestOrientation = orientationError; }
    if (positionError <= POSITION_TOLERANCE && orientationError <= ORIENTATION_TOLERANCE) return { success: true, joints: q, positionError, orientationError, iterations: iterations + 1 };
    const error = [...pe, ...scale3(oe, 0.72)];
    // geometricJacobian stores one six-dimensional column per joint.
    // Damped least squares: dq = Jᵀ (J Jᵀ + λ²I)⁻¹ e.
    const columns = geometricJacobian(q).map(column => [column[0], column[1], column[2], column[3] * 0.72, column[4] * 0.72, column[5] * 0.72]);
    const normal = Array.from({ length: 6 }, (_, r) => Array.from({ length: 6 }, (_, c) => columns.reduce((s, column) => s + column[r] * column[c], 0) + (r === c ? lambda * lambda : 0)));
    const solved = solveLinear(normal, error);
    if (!solved) break;
    const delta = columns.map(column => column.reduce((sum, value, i) => sum + value * solved[i], 0));
    const limited = delta.map(d => Math.max(-0.16, Math.min(0.16, d)));
    const candidate = clampJoints(q.map((v, i) => v + limited[i]) as JointVector, MODEL.jointLimits);
    const next = forwardKinematics(candidate).pose;
    const nextScore = length3(sub3(target.position, next.position)) + length3(orientationErrorVector(target.orientation, next.orientation)) * 0.22;
    if (nextScore > score) lambda = Math.min(0.6, lambda * 1.45);
    else { q = candidate; lambda = Math.max(0.008, lambda * 0.92); }
  }
  const bestPose = forwardKinematics(bestQ).pose;
  const positionError = length3(sub3(target.position, bestPose.position));
  const orientationError = length3(orientationErrorVector(target.orientation, bestPose.orientation));
  const limitsReached = bestQ.some((v, i) => Math.abs(v - MODEL.jointLimits[i][0]) < 1e-4 || Math.abs(v - MODEL.jointLimits[i][1]) < 1e-4);
  return { success: positionError <= POSITION_TOLERANCE && orientationError <= ORIENTATION_TOLERANCE, joints: bestQ, positionError, orientationError, iterations, reason: limitsReached ? "Best solution is constrained by a joint limit." : "Target did not converge within the iteration limit; it may be unreachable or poorly conditioned." };
}

export function poseAtPosition(position: Vec3, reference: Pose): Pose { return { position, orientation: reference.orientation }; }
