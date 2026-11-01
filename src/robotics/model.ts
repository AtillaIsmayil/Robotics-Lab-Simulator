import type { JointVector, Mat3, RobotModel, Vec3 } from "./types";
import { identity4, mat3Vec, mat4Mul, rotation4, rotX, rotY, rotZ, transformDirection4, transformPoint4, translate4 } from "./math";

// World frame: X right, Y up, Z toward the operator. Angles are radians, lengths meters.
// The arm is a serial revolute chain, not a vendor-specific robot. Its wrist has intersecting
// pitch/yaw/roll axes after a two-link shoulder/elbow arm. Tool +X is the gripper approach axis.
export const MODEL: RobotModel = {
  baseHeight: 0.42, shoulderOffset: 0.18, upperArm: 0.82, forearm: 0.72, wristLink: 0.20, toolLength: 0.16,
  jointLimits: [[-Math.PI, Math.PI], [-2.55, 2.15], [-2.65, 2.65], [-Math.PI, Math.PI], [-2.35, 2.35], [-Math.PI, Math.PI]],
  linkRadii: [0.13, 0.075, 0.065, 0.055, 0.05, 0.045],
};
export const HOME_JOINTS: JointVector = [0, 0.48, -1.05, 0.55, 0.2, 0];
export const ARM_AXES_LOCAL: Vec3[] = [[0, 1, 0], [0, 0, 1], [0, 0, 1], [0, 0, 1], [0, 1, 0], [1, 0, 0]];

export function forwardKinematics(q: JointVector, model: RobotModel = MODEL) {
  let t = mat4Mul(identity4, translate4(0, model.baseHeight, 0));
  const points: Vec3[] = [transformPoint4(t, [0, 0, 0])];
  const axes: Vec3[] = [];
  const rotations = [rotY(q[0]), rotZ(q[1]), rotZ(q[2]), rotZ(q[3]), rotY(q[4]), rotX(q[5])];
  axes.push(transformDirection4(t, [0, 1, 0]));
  t = mat4Mul(t, rotation4(rotations[0]));
  t = mat4Mul(t, translate4(0, model.shoulderOffset, 0)); points.push(transformPoint4(t, [0, 0, 0]));
  for (let i = 1; i < 6; i++) {
    const local = ARM_AXES_LOCAL[i];
    axes.push(transformDirection4(t, local));
    t = mat4Mul(t, rotation4(rotations[i]));
    const length = i === 1 ? model.upperArm : i === 2 ? model.forearm : i === 3 ? model.wristLink : i === 5 ? model.toolLength : 0;
    if (length > 0) { t = mat4Mul(t, translate4(length, 0, 0)); points.push(transformPoint4(t, [0, 0, 0])); }
  }
  return { pose: { position: transformPoint4(t, [0, 0, 0]), orientation: [t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]] as Mat3 }, joints: points, axes };
}

export function jointOrigins(q: JointVector, model: RobotModel = MODEL) {
  const fk = forwardKinematics(q, model);
  // Origins match the six rotary joints: base, shoulder, elbow, wrist-pitch, wrist-yaw, wrist-roll.
  return [fk.joints[0], fk.joints[1], fk.joints[2], fk.joints[3], fk.joints[4], fk.joints[4]];
}
