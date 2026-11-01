import assert from "node:assert/strict";
import test from "node:test";
import { SimulationEngine, makeInitialSnapshot } from "./engine";
import { forwardKinematics, MODEL, HOME_JOINTS } from "@/robotics/model";
import { length3, sub3 } from "@/robotics/math";

test("manual joint inputs clamp to the model limits and unreachable targets are reported", () => {
  const engine = new SimulationEngine();
  engine.setJoints([20, -20, 20, 20, -20, 20]);
  engine.snapshot.joints.forEach((value, i) => assert.ok(value >= MODEL.jointLimits[i][0] && value <= MODEL.jointLimits[i][1]));
  engine.setTarget([5, 5, 5]);
  assert.equal(engine.snapshot.ikStatus?.success, false);
  assert.equal(engine.snapshot.targetJoints, null);
});

test("the initial target matches the actual home tool pose", () => {
  const engine = new SimulationEngine();
  const home = forwardKinematics(HOME_JOINTS).pose;
  assert.deepEqual(engine.snapshot.targetPose.position, home.position);
  assert.deepEqual(engine.snapshot.targetPose.orientation, home.orientation);
});

test("one complete cycle attaches, transports, and releases an object at a measured pose", () => {
  const engine = new SimulationEngine();
  engine.snapshot = { ...makeInitialSnapshot(), obstacles: [] };
  assert.equal(engine.startCycle("joint"), true);
  for (let i = 0; i < 20_000 && !engine.snapshot.objects.some(item => item.id === engine.snapshot.activeObjectId && item.status === "attached"); i++) engine.advanceFixed(1);
  const carried = engine.snapshot.objects.find(item => item.id === engine.snapshot.activeObjectId && item.status === "attached");
  assert.equal(carried?.status, "attached");
  const attachmentPosition = carried!.position;
  engine.advanceFixed(60);
  const movedPosition = engine.snapshot.objects.find(item => item.id === carried!.id)!.position;
  assert.ok(length3(sub3(movedPosition, attachmentPosition)) > 0.005, "attached object must follow the moving tool pose");
  const result = engine.runCycleToCompletion(90);
  assert.ok(result);
  assert.equal(result.completed, true, result.failure);
  assert.equal(result.success, true, result.failure);
  assert.ok(result.cycleTimeSec > 0);
  assert.ok(result.placementErrorMm !== null && Number.isFinite(result.placementErrorMm));
  const placed = engine.snapshot.objects.find(item => item.id === result.objectId);
  assert.equal(placed?.status, "placed");
  assert.ok(placed?.releasePosition);
  assert.ok(length3(sub3(placed!.releasePosition!, placed!.intendedPosition!)) < 0.01);
});

test("pause freezes simulation time and resume finishes the same operation", () => {
  const engine = new SimulationEngine();
  engine.snapshot = { ...makeInitialSnapshot(), obstacles: [] };
  assert.equal(engine.startCycle("joint"), true);
  engine.advanceFixed(240);
  engine.pause();
  const pausedTime = engine.snapshot.simulationTime;
  engine.advanceFixed(240);
  assert.equal(engine.snapshot.simulationTime, pausedTime);
  engine.resume();
  const result = engine.runCycleToCompletion(90);
  assert.ok(result?.completed);
});

test("the engine can execute at least twenty sequential sort operations", () => {
  const engine = new SimulationEngine();
  engine.startContinuous();
  const maximumSteps = 800_000;
  for (let i = 0; i < maximumSteps && engine.snapshot.cycleResults.length < 20; i++) engine.advanceFixed(1);
  assert.ok(engine.snapshot.cycleResults.length >= 20, `completed ${engine.snapshot.cycleResults.length} cycles`);
  assert.ok(engine.snapshot.cycleResults.every(result => result.completed));
});

