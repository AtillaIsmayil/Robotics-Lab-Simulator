import assert from "node:assert/strict";
import test from "node:test";
import { forwardKinematics, HOME_JOINTS, MODEL } from "./model";
import { geometricJacobian, inverseKinematics } from "./kinematics";
import { checkConfiguration, verifyPath } from "./collision";
import { planMotion } from "./planning";
import { length3, orientationDistance, sub3 } from "./math";
import type { JointVector, Obstacle } from "./types";

test("homogeneous FK returns a finite rigid tool pose and six joint axes", () => {
  const q: JointVector = [0.1, -0.35, 0.9, -0.58, 0.2, 0.05];
  const result = forwardKinematics(q);
  assert.equal(result.axes.length, 6);
  assert.equal(result.joints.length, 6);
  assert.ok(result.pose.position.every(Number.isFinite));
  const r = result.pose.orientation;
  for (let row = 0; row < 3; row++) {
    const norm = r[row * 3] ** 2 + r[row * 3 + 1] ** 2 + r[row * 3 + 2] ** 2;
    assert.ok(Math.abs(norm - 1) < 1e-9, `rotation row ${row} is not unit length`);
  }
  assert.ok(Math.abs(length3(sub3(result.joints[5], result.joints[4])) - MODEL.toolLength) < 1e-9);
});

test("geometric Jacobian translation columns agree with finite differences", () => {
  const q: JointVector = [0.12, -0.42, 1.0, -0.5, 0.24, -0.08];
  const jacobian = geometricJacobian(q);
  const base = forwardKinematics(q).pose.position;
  const epsilon = 1e-6;
  for (let joint = 0; joint < 6; joint++) {
    const changed = [...q] as JointVector; changed[joint] += epsilon;
    const point = forwardKinematics(changed).pose.position;
    const numeric = sub3(point, base).map(v => v / epsilon);
    const error = Math.hypot(numeric[0] - jacobian[joint][0], numeric[1] - jacobian[joint][1], numeric[2] - jacobian[joint][2]);
    assert.ok(error < 2e-5, `joint ${joint + 1} Jacobian error ${error}`);
  }
});

test("damped least-squares IK converges to a reachable pose within limits", () => {
  const expected: JointVector = [0.18, -0.38, 0.93, -0.55, 0.25, 0.12];
  const target = forwardKinematics(expected).pose;
  const result = inverseKinematics(target, HOME_JOINTS);
  assert.equal(result.success, true, result.reason);
  assert.ok(result.positionError <= 0.004);
  assert.ok(result.orientationError <= 0.025);
  result.joints.forEach((angle, i) => assert.ok(angle >= MODEL.jointLimits[i][0] && angle <= MODEL.jointLimits[i][1]));
});

test("IK reports unreachable poses and remains finite near a straight-arm singularity", () => {
  const unreachable = inverseKinematics({ position: [5, 5, 5], orientation: forwardKinematics(HOME_JOINTS).pose.orientation }, HOME_JOINTS);
  assert.equal(unreachable.success, false);
  assert.ok(Number.isFinite(unreachable.positionError));
  const nearSingular = inverseKinematics(forwardKinematics([0, 0, 0, 0, 0, 0]).pose, [0, 0, 0, 0, 0, 0]);
  assert.ok(nearSingular.joints.every(Number.isFinite));
  assert.ok(Number.isFinite(orientationDistance(forwardKinematics(nearSingular.joints).pose.orientation, forwardKinematics([0, 0, 0, 0, 0, 0]).pose.orientation)));
});

test("capsule checks detect obstacle contact and verified paths sample intermediate states", () => {
  const straight: JointVector = [0, 0, 0, 0, 0, 0];
  const obstacle: Obstacle = { id: "test", label: "test sphere", kind: "sphere", position: [1, 0.6, 0], radius: 0.2 };
  assert.equal(checkConfiguration(straight, [obstacle]).collision, true);
  assert.equal(checkConfiguration(straight, []).collision, false);
  const path = verifyPath([straight, [0, 0.3, 0, 0, 0, 0]], [obstacle]);
  assert.equal(path.collision, true);
  assert.equal(path.source, "test sphere");
});

test("joint, Cartesian, and seeded RRT planners return verified safe paths in an empty cell", () => {
  const start: JointVector = HOME_JOINTS;
  const goal: JointVector = [0.12, -0.4, 0.97, -0.54, 0.22, 0.09];
  const target = forwardKinematics(goal).pose;
  for (const strategy of ["joint", "cartesian", "rrt"] as const) {
    const trajectory = planMotion(start, target, strategy, [], 1234);
    assert.equal(trajectory.success, true, `${strategy}: ${trajectory.reason}`);
    assert.equal(trajectory.verified, true);
    assert.equal(trajectory.collision, false);
    assert.ok(trajectory.configurations.length >= 2);
  }
});

