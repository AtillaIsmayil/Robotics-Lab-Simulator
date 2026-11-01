import type { JointVector, Obstacle, PlanningStrategy, Pose, Vec3 } from "@/robotics/types";
import { forwardKinematics, HOME_JOINTS, MODEL } from "@/robotics/model";
import { identity3, lerpJoints, mat3Vec, transpose3 } from "@/robotics/math";
import { checkConfiguration, checkObjectAgainstBoxes, checkObjectSphere } from "@/robotics/collision";
import { planMotion } from "@/robotics/planning";
import { inverseKinematics } from "@/robotics/kinematics";

export type ItemColor = "red" | "blue" | "green" | "yellow";
export type Shape = "box" | "sphere" | "cylinder";
export type SceneObject = { id: string; color: ItemColor; shape: Shape; size: number; position: Vec3; status: "on-belt" | "attached" | "placed" | "failed"; intendedPosition?: Vec3; releasePosition?: Vec3 };
export type Container = { id: ItemColor; name: string; position: Vec3; color: string };
export type CycleResult = { id: number; objectId: string; strategy: PlanningStrategy; success: boolean; completed: boolean; placementErrorMm: number | null; cycleTimeSec: number; collisions: number; minimumClearanceM: number | null; failure?: string };
type MotionTask = { kind: "move"; path: JointVector[]; index: number; elapsed: number; duration: number; phase?: string } | { kind: "gripper"; open: boolean; duration: number } | { kind: "attach" } | { kind: "release" };

export type SimulationSnapshot = {
  simulationTime: number;
  joints: JointVector;
  targetJoints: JointVector | null;
  objects: SceneObject[];
  containers: Container[];
  obstacles: Obstacle[];
  trajectory: Vec3[];
  trajectoryStatus: "idle" | "safe" | "warning" | "collision" | "failed";
  trajectoryMessage: string;
  gripperOpen: boolean;
  gripperWidth: number;
  running: boolean;
  paused: boolean;
  continuous: boolean;
  currentPhase: string;
  activeObjectId: string | null;
  cycleStartTime: number | null;
  cycleResults: CycleResult[];
  collisionEvents: { time: number; source: string }[];
  collisionCount: number;
  minimumClearanceM: number;
  speed: number;
  acceleration: number;
  strategy: PlanningStrategy;
  targetPose: Pose;
  ikStatus: { success: boolean; positionErrorMm: number; orientationErrorDeg: number; reason?: string } | null;
  error: string | null;
};

export const FIXED_DT = 1 / 120;
export const CONTAINERS: Container[] = [
  { id: "red", name: "A · RED", position: [0.72, 0.17, -0.5], color: "#f05a55" },
  { id: "blue", name: "B · BLUE", position: [1.06, 0.17, -0.5], color: "#4e9cf5" },
  { id: "green", name: "C · GREEN", position: [0.72, 0.17, -0.84], color: "#41c98e" },
  { id: "yellow", name: "D · YELLOW", position: [1.06, 0.17, -0.84], color: "#f3c34e" },
];

const palette: ItemColor[] = ["red", "blue", "green", "yellow"];
const shapes: Shape[] = ["box", "cylinder", "sphere"];
export const makeObjects = (): SceneObject[] => Array.from({ length: 24 }, (_, i) => ({
  id: `part-${String(i + 1).padStart(2, "0")}`, color: palette[i % 4], shape: shapes[i % 3], size: [0.095, 0.11, 0.085][i % 3],
  position: [0.2 + (i % 6) * 0.16, 0.215, 0.55 + Math.floor(i / 6) * 0.15], status: "on-belt",
}));

export const defaultObstacles = (): Obstacle[] => [
  { id: "mast", label: "Safety mast", kind: "sphere", position: [-0.5, 0.75, 0.2], radius: 0.13 },
];

function containerCollisionBoxes(container: Container) {
  return [
    { label: `${container.name} wall`, position: [container.position[0], container.position[1] + 0.045, container.position[2] + 0.15] as Vec3, size: [0.32, 0.24, 0.025] as Vec3 },
    { label: `${container.name} wall`, position: [container.position[0], container.position[1] + 0.045, container.position[2] - 0.15] as Vec3, size: [0.32, 0.24, 0.025] as Vec3 },
    { label: `${container.name} wall`, position: [container.position[0] + 0.15, container.position[1] + 0.045, container.position[2]] as Vec3, size: [0.025, 0.24, 0.28] as Vec3 },
    { label: `${container.name} wall`, position: [container.position[0] - 0.15, container.position[1] + 0.045, container.position[2]] as Vec3, size: [0.025, 0.24, 0.28] as Vec3 },
    { label: `${container.name} floor`, position: [container.position[0], container.position[1] - 0.085, container.position[2]] as Vec3, size: [0.32, 0.025, 0.32] as Vec3 },
  ];
}

// Start with a target exactly at the model's home tool pose so the initial
// position and orientation readouts are internally consistent.
const defaultTarget: Pose = forwardKinematics(HOME_JOINTS).pose;
const sortingOrientation: Pose["orientation"] = [0, 1, 0, -1, 0, 0, 0, 0, 1];

export function makeInitialSnapshot(): SimulationSnapshot {
  return {
    simulationTime: 0, joints: HOME_JOINTS, targetJoints: null, objects: makeObjects(), containers: CONTAINERS,
    obstacles: defaultObstacles(), trajectory: [], trajectoryStatus: "idle", trajectoryMessage: "No path planned",
    gripperOpen: true, gripperWidth: 0.13, running: false, paused: false, continuous: false, currentPhase: "READY",
    activeObjectId: null, cycleStartTime: null, cycleResults: [], collisionEvents: [], collisionCount: 0,
    minimumClearanceM: Infinity, speed: 1, acceleration: 1, strategy: "joint", targetPose: defaultTarget, ikStatus: null, error: null,
  };
}

function motionDuration(a: JointVector, b: JointVector, speed: number, acceleration: number) {
  let scalarVelocity = Infinity, scalarAcceleration = Infinity;
  for (let i = 0; i < 6; i++) {
    const d = Math.abs(b[i] - a[i]);
    if (d > 1e-7) { scalarVelocity = Math.min(scalarVelocity, (2.1 * speed) / d); scalarAcceleration = Math.min(scalarAcceleration, (4.0 * acceleration) / d); }
  }
  if (!Number.isFinite(scalarVelocity)) return 0.08;
  const ramp = scalarVelocity / scalarAcceleration;
  const rampDistance = 0.5 * scalarAcceleration * ramp * ramp;
  const time = rampDistance >= 0.5 ? 2 * Math.sqrt(1 / scalarAcceleration) : 2 * ramp + (1 - 2 * rampDistance) / scalarVelocity;
  return Math.max(0.08, time);
}

function trapezoidProgress(t: number, duration: number, a: JointVector, b: JointVector, speed: number, acceleration: number) {
  if (t >= duration) return 1;
  let vmax = Infinity, amax = Infinity;
  for (let i = 0; i < 6; i++) { const d = Math.abs(b[i] - a[i]); if (d > 1e-7) { vmax = Math.min(vmax, 2.1 * speed / d); amax = Math.min(amax, 4 * acceleration / d); } }
  if (!Number.isFinite(vmax)) return 1;
  const rampTime = Math.min(vmax / amax, Math.sqrt(1 / amax));
  const peakSpeed = amax * rampTime;
  const rampDistance = 0.5 * amax * rampTime * rampTime;
  const cruiseTime = Math.max(0, (1 - 2 * rampDistance) / peakSpeed);
  if (t < rampTime) return 0.5 * amax * t * t;
  if (t < rampTime + cruiseTime) return rampDistance + peakSpeed * (t - rampTime);
  const remaining = Math.max(0, duration - t);
  return 1 - 0.5 * amax * remaining * remaining;
}

function attachedPosition(q: JointVector, localOffset: Vec3): Vec3 {
  const pose = forwardKinematics(q).pose;
  const rotated = mat3Vec(pose.orientation, localOffset);
  return [pose.position[0] + rotated[0], pose.position[1] + rotated[1], pose.position[2] + rotated[2]];
}

export class SimulationEngine {
  snapshot = makeInitialSnapshot();
  private tasks: MotionTask[] = [];
  private taskIndex = 0;
  private accumulator = 0;
  private motionOnly = false;
  private pendingContinuousCycle = false;
  private attachedLocalOffset: Vec3 | null = null;
  private activeObject: SceneObject | null = null;
  private currentCycleCollisions = 0;
  private currentCycleClearance = Infinity;
  private selectedStrategy: PlanningStrategy = "joint";
  private activeContacts = new Set<string>();

  reset() { this.snapshot = makeInitialSnapshot(); this.tasks = []; this.taskIndex = 0; this.activeObject = null; this.attachedLocalOffset = null; this.selectedStrategy = "joint"; this.accumulator = 0; this.motionOnly = false; this.pendingContinuousCycle = false; return this.snapshot; }

  setJoints(joints: JointVector) {
    if (this.snapshot.running) return;
    const bounded = joints.map((v, i) => Math.max(MODEL.jointLimits[i][0], Math.min(MODEL.jointLimits[i][1], v))) as JointVector;
    this.snapshot = { ...this.snapshot, joints: bounded, targetJoints: bounded };
    this.refreshConfiguration();
  }

  setTarget(position: Vec3) {
    const targetPose = { ...this.snapshot.targetPose, position };
    const ik = inverseKinematics(targetPose, this.snapshot.joints);
    this.snapshot = { ...this.snapshot, targetPose, targetJoints: ik.success ? ik.joints : null, ikStatus: { success: ik.success, positionErrorMm: ik.positionError * 1000, orientationErrorDeg: ik.orientationError * 180 / Math.PI, reason: ik.reason }, error: ik.success ? null : ik.reason ?? "Target unreachable" };
  }

  moveToTarget() {
    if (this.snapshot.running || !this.snapshot.targetJoints) return false;
    const plan = planMotion(this.snapshot.joints, this.snapshot.targetPose, this.snapshot.strategy, this.snapshot.obstacles, 613);
    this.snapshot = { ...this.snapshot, trajectory: plan.positions, trajectoryStatus: plan.success ? (plan.minimumClearance < 0.08 ? "warning" : "safe") : plan.collision ? "collision" : "failed",
      trajectoryMessage: plan.success ? `Path verified · ${(plan.minimumClearance * 1000).toFixed(0)} mm minimum clearance` : plan.reason ?? "Planning failed", error: plan.success ? null : plan.reason ?? "Planning failed" };
    if (!plan.success) return false;
    this.tasks = [{ kind: "move", path: plan.configurations, index: 0, elapsed: 0, duration: 0 }];
    this.taskIndex = 0; this.activeObject = null; this.motionOnly = true;
    this.snapshot = { ...this.snapshot, running: true, paused: false, cycleStartTime: null, currentPhase: "MOVING TO TARGET" };
    return true;
  }

  setStrategy(strategy: PlanningStrategy) { this.snapshot = { ...this.snapshot, strategy }; }
  setSpeed(speed: number) { this.snapshot = { ...this.snapshot, speed: Math.max(0.25, Math.min(2.5, speed)) }; }
  setAcceleration(acceleration: number) { this.snapshot = { ...this.snapshot, acceleration: Math.max(0.25, Math.min(2.5, acceleration)) }; }
  setObstacles(obstacles: Obstacle[]) { this.snapshot = { ...this.snapshot, obstacles }; this.refreshConfiguration(); }
  setContinuous(continuous: boolean) { if (continuous) this.startContinuous(); else this.snapshot = { ...this.snapshot, continuous: false }; }
  startContinuous() { this.snapshot = { ...this.snapshot, continuous: true }; if (!this.snapshot.running && !this.snapshot.paused) this.startCycle(this.snapshot.strategy); }
  pause() { this.snapshot = { ...this.snapshot, paused: true, running: false, currentPhase: "PAUSED" }; }
  resume() { if (this.tasks.length) this.snapshot = { ...this.snapshot, paused: false, running: true, currentPhase: "RESUMING" }; else this.startCycle(this.snapshot.strategy); }
  openGripper() { this.snapshot = { ...this.snapshot, gripperOpen: true, gripperWidth: 0.13 }; }
  closeGripper() { this.snapshot = { ...this.snapshot, gripperOpen: false, gripperWidth: 0.035 }; }

  startCycle(strategy = this.snapshot.strategy, objectId?: string, seedOffset = 0) {
    if (this.snapshot.running || this.snapshot.paused) return false;
    const queued = this.snapshot.objects.filter(o => o.status === "on-belt" && (!objectId || o.id === objectId));
    const queuedObject = objectId ? queued[0] : queued.sort((a, b) => Math.hypot(a.position[0] - 0.82, a.position[2] - 0.8) - Math.hypot(b.position[0] - 0.82, b.position[2] - 0.8))[0];
    if (!queuedObject) { this.pendingContinuousCycle = false; this.snapshot = { ...this.snapshot, continuous: false, running: false, currentPhase: "QUEUE EMPTY", error: "No objects remain on the conveyor." }; return false; }
    this.selectedStrategy = strategy;
    const container = this.snapshot.containers.find(c => c.id === queuedObject.color);
    const previousParts = this.snapshot.objects.filter(o => o.status === "placed" && o.color === queuedObject.color).length;
    const slot = previousParts % 9;
    const object = { ...queuedObject, intendedPosition: container ? [container.position[0] + ((slot % 3) - 1) * 0.07, container.position[1], container.position[2] + (Math.floor(slot / 3) - 1) * 0.07] as Vec3 : undefined };
    this.activeObject = object; this.currentCycleCollisions = 0; this.currentCycleClearance = Infinity;
    this.activeContacts.clear();
    this.snapshot = { ...this.snapshot, objects: this.snapshot.objects.map(o => o.id === object.id ? object : o) };
    this.taskIndex = 0; this.tasks = [];
    const target = (position: Vec3): Pose => ({ position, orientation: sortingOrientation });
    const approachHeight = 0.28;
      const placement = object.intendedPosition ?? this.snapshot.containers.find(c => c.id === object.color)?.position ?? [1, 0.2, 0];
    const approachPick = target([object.position[0], object.position[1] + approachHeight, object.position[2]]);
    const grasp = target(object.position);
    const approachPlace = target([placement[0], placement[1] + approachHeight, placement[2]]);
    const release = target(placement);
    const homePose = forwardKinematics(HOME_JOINTS).pose;
    const poses: Array<[string, Pose]> = [["APPROACH · PICK", approachPick], ["GRASP", grasp], ["LIFT", approachPick], ["TRANSFER", approachPlace], ["PLACE", release], ["RETREAT", approachPlace], ["RETURN HOME", homePose]];
    let cursor = this.snapshot.joints;
    const trajectory: Vec3[] = [forwardKinematics(cursor).pose.position];
    let failedReason: string | null = null, verified = true, minClearance = Infinity;
    for (let i = 0; i < poses.length; i++) {
      const [phase, pose] = poses[i];
      if (i === 2) this.tasks.push({ kind: "gripper", open: false, duration: 0.28 }, { kind: "attach" });
      if (i === 5) this.tasks.push({ kind: "gripper", open: true, duration: 0.25 }, { kind: "release" });
      const plan = planMotion(cursor, pose, strategy, this.snapshot.obstacles, object.id.length * 29 + i * 131 + this.snapshot.cycleResults.length * 17 + seedOffset * 1009);
      if (!plan.success) { failedReason = `${phase}: ${plan.reason}`; verified = plan.verified && !plan.collision; break; }
      minClearance = Math.min(minClearance, plan.minimumClearance);
      verified = verified && plan.verified && !plan.collision;
      trajectory.push(...plan.positions);
      this.tasks.push({ kind: "move", path: plan.configurations, index: 0, elapsed: 0, duration: 0 });
      cursor = plan.configurations[plan.configurations.length - 1];
      // Set the semantic phase when each motion begins.
      const addedTask = this.tasks[this.tasks.length - 1];
      if (addedTask.kind === "move") addedTask.phase = phase;
    }
    this.snapshot = { ...this.snapshot, strategy, running: !failedReason, paused: false, continuous: this.snapshot.continuous, activeObjectId: object.id,
      cycleStartTime: this.snapshot.simulationTime, currentPhase: failedReason ? "PLANNING FAILED" : "APPROACH · PICK", trajectory,
      trajectoryStatus: failedReason ? "failed" : minClearance < 0.08 ? "warning" : verified ? "safe" : "failed",
      trajectoryMessage: failedReason ?? (minClearance < 0.08 ? `Verified, minimum clearance ${(minClearance * 1000).toFixed(0)} mm` : "Trajectory verified collision-free"),
      minimumClearanceM: Math.min(this.snapshot.minimumClearanceM, minClearance), error: failedReason };
    if (failedReason) this.finishCycle(false, failedReason);
    else {
      // Initialize each path segment timing from the actual configured speed and acceleration.
      for (const task of this.tasks) if (task.kind === "move") task.duration = motionDuration(task.path[0], task.path[1] ?? task.path[0], this.snapshot.speed, this.snapshot.acceleration);
    }
    return true;
  }

  tick(realDelta = FIXED_DT) {
    // A fixed internal timestep keeps trajectories and metrics independent from UI rendering frequency.
    this.accumulator += Math.max(0, Math.min(0.25, realDelta));
    let steps = 0;
    while (this.accumulator >= FIXED_DT && steps < 30) { this.fixedStep(FIXED_DT); this.accumulator -= FIXED_DT; steps++; }
    return this.snapshot;
  }

  advanceFixed(steps: number) { for (let i = 0; i < steps; i++) this.fixedStep(FIXED_DT); return this.snapshot; }

  runCycleToCompletion(maxSeconds = 90) {
    if (!this.snapshot.running && !this.snapshot.paused) this.startCycle(this.snapshot.strategy);
    const maxSteps = Math.ceil(maxSeconds / FIXED_DT);
    for (let i = 0; i < maxSteps && (this.snapshot.running || this.snapshot.paused); i++) {
      if (this.snapshot.paused) this.resume();
      this.fixedStep(FIXED_DT);
      if (!this.snapshot.running && this.snapshot.cycleResults.length) break;
    }
    return this.snapshot.cycleResults[this.snapshot.cycleResults.length - 1] ?? null;
  }

  private fixedStep(dt: number) {
    if (this.snapshot.paused) return;
    this.snapshot = { ...this.snapshot, simulationTime: this.snapshot.simulationTime + dt };
    if (!this.snapshot.running) {
      if (this.pendingContinuousCycle) { this.pendingContinuousCycle = false; this.startCycle(this.snapshot.strategy); return; }
      this.advanceConveyor(dt); return;
    }
    let task = this.tasks[this.taskIndex];
    while (task && task.kind !== "move") { this.processDiscreteTask(task); this.taskIndex++; task = this.tasks[this.taskIndex]; }
    if (!task) {
      if (this.motionOnly) { this.tasks = []; this.motionOnly = false; this.snapshot = { ...this.snapshot, running: false, currentPhase: "TARGET REACHED", targetJoints: this.snapshot.joints }; }
      else this.finishCycle(true);
      return;
    }
    if (task.kind !== "move") return;
    const move = task;
    const from = move.path[move.index], to = move.path[move.index + 1];
    if (!from || !to) { this.taskIndex++; return; }
    const duration = Math.max(0.08, motionDuration(from, to, this.snapshot.speed, this.snapshot.acceleration));
    move.elapsed += dt;
    const progress = trapezoidProgress(move.elapsed, duration, from, to, this.snapshot.speed, this.snapshot.acceleration);
    this.snapshot = { ...this.snapshot, joints: lerpJoints(from, to, progress), currentPhase: move.phase ?? "MOVING" };
    this.updateAttachedObject();
    const contacts = new Set<string>();
    const check = checkConfiguration(this.snapshot.joints, this.snapshot.obstacles);
    this.recordClearance(check.minimumClearance);
    if (check.collision) { const source = check.source ?? "obstacle"; contacts.add(`robot/${source}`); this.recordCollision(source, `robot/${source}`); }
    if (this.activeObject?.status === "attached") {
      const objectCheck = checkObjectSphere(this.activeObject.position, this.activeObject.size * 0.55, this.snapshot.obstacles);
      this.recordClearance(objectCheck.minimumClearance);
      if (objectCheck.collision) { const source = `object / ${objectCheck.source}`; const key = `${this.activeObject.id}/${objectCheck.source}`; contacts.add(key); this.recordCollision(source, key); }
    }
    this.activeContacts = contacts;
    if (move.elapsed >= duration) {
      move.index++;
      if (move.index >= move.path.length - 1) { this.snapshot = { ...this.snapshot, joints: [...move.path[move.path.length - 1]] as JointVector }; this.taskIndex++; }
      else { move.elapsed = 0; }
    }
  }

  private processDiscreteTask(task: MotionTask) {
    if (task.kind === "gripper") { this.snapshot = { ...this.snapshot, gripperOpen: task.open, gripperWidth: task.open ? 0.13 : 0.035, currentPhase: task.open ? "RELEASE" : "GRIP" }; return; }
    if (task.kind === "attach" && this.activeObject) {
      const pose = forwardKinematics(this.snapshot.joints).pose;
      const relative = [this.activeObject.position[0] - pose.position[0], this.activeObject.position[1] - pose.position[1], this.activeObject.position[2] - pose.position[2]] as Vec3;
      this.attachedLocalOffset = mat3Vec(transpose3(pose.orientation), relative);
      this.activeObject = { ...this.activeObject, status: "attached" };
      this.snapshot = { ...this.snapshot, objects: this.snapshot.objects.map(o => o.id === this.activeObject?.id ? this.activeObject : o), currentPhase: "OBJECT ATTACHED" };
      return;
    }
    if (task.kind === "release" && this.activeObject) {
      const container = this.snapshot.containers.find(c => c.id === this.activeObject?.color);
      const placed = { ...this.activeObject, status: "placed" as const, intendedPosition: this.activeObject.intendedPosition ?? container?.position, releasePosition: [...this.activeObject.position] as Vec3 };
      this.activeObject = placed; this.attachedLocalOffset = null;
      this.snapshot = { ...this.snapshot, objects: this.snapshot.objects.map(o => o.id === placed.id ? placed : o), currentPhase: "OBJECT RELEASED" };
      const objectCheck = checkObjectSphere(placed.position, placed.size * 0.55, this.snapshot.obstacles);
      this.recordClearance(objectCheck.minimumClearance);
      if (objectCheck.collision) this.recordCollision(`object / ${objectCheck.source}`, `${placed.id}/${objectCheck.source}`);
      if (container) {
        const containerCheck = checkObjectAgainstBoxes(placed.position, placed.size * 0.55, containerCollisionBoxes(container));
        if (containerCheck.collision) this.recordCollision(`object / ${containerCheck.source}`, `${placed.id}/${containerCheck.source}`);
      }
    }
  }

  private updateAttachedObject() {
    if (!this.activeObject || this.activeObject.status !== "attached" || !this.attachedLocalOffset) return;
    this.activeObject = { ...this.activeObject, position: attachedPosition(this.snapshot.joints, this.attachedLocalOffset) };
    this.snapshot = { ...this.snapshot, objects: this.snapshot.objects.map(o => o.id === this.activeObject?.id ? this.activeObject! : o) };
  }

  private advanceConveyor(dt: number) {
    const speed = 0.12;
    const contacts = new Set<string>();
    const next = this.snapshot.objects.map(item => {
      if (item.status !== "on-belt") return item;
      const x = item.position[0] + speed * dt;
      const moved = { ...item, position: [x > 1.08 ? 0.2 : x, item.position[1], item.position[2]] as Vec3 };
      const check = checkObjectSphere(moved.position, moved.size * 0.55, this.snapshot.obstacles);
      if (check.collision) { const key = `${moved.id}/${check.source}`; contacts.add(key); this.recordCollision(`object / ${check.source}`, key); }
      return moved;
    });
    this.snapshot = { ...this.snapshot, objects: next };
    this.activeContacts = contacts;
  }

  private recordClearance(clearance: number) {
    this.currentCycleClearance = Math.min(this.currentCycleClearance, clearance);
    this.snapshot = { ...this.snapshot, minimumClearanceM: Math.min(this.snapshot.minimumClearanceM, clearance) };
  }
  private recordCollision(source: string, key: string) {
    if (this.activeContacts.has(key)) return;
    this.currentCycleCollisions++;
    this.snapshot = { ...this.snapshot, collisionCount: this.snapshot.collisionCount + 1, collisionEvents: [...this.snapshot.collisionEvents, { time: this.snapshot.simulationTime, source }].slice(-100) };
  }

  private finishCycle(plannedSuccess: boolean, failure?: string) {
    this.motionOnly = false;
    let object = this.activeObject;
    if (!plannedSuccess && object?.status === "on-belt") {
      object = { ...object, status: "failed" };
      this.activeObject = object;
      this.snapshot = { ...this.snapshot, objects: this.snapshot.objects.map(item => item.id === object?.id ? object! : item) };
    }
    const intended = object?.intendedPosition ?? this.snapshot.containers.find(c => c.id === object?.color)?.position;
    const released = object?.releasePosition;
    const placementErrorMm = intended && released ? Math.hypot(intended[0] - released[0], intended[1] - released[1], intended[2] - released[2]) * 1000 : null;
    const cycleTimeSec = this.snapshot.cycleStartTime === null ? 0 : this.snapshot.simulationTime - this.snapshot.cycleStartTime;
    const completed = plannedSuccess && placementErrorMm !== null;
    const cycle: CycleResult = { id: this.snapshot.cycleResults.length + 1, objectId: object?.id ?? "none", strategy: this.selectedStrategy,
      success: completed && this.currentCycleCollisions === 0, completed, placementErrorMm, cycleTimeSec,
      collisions: this.currentCycleCollisions, minimumClearanceM: Number.isFinite(this.currentCycleClearance) ? this.currentCycleClearance : null, failure: failure ?? (this.currentCycleCollisions ? "Collision detected during execution." : undefined) };
    this.tasks = []; this.taskIndex = 0; this.activeObject = null; this.attachedLocalOffset = null;
    this.snapshot = { ...this.snapshot, running: false, paused: false, activeObjectId: null, cycleStartTime: null,
      currentPhase: cycle.success ? "CYCLE COMPLETE" : "CYCLE FAILED", cycleResults: [...this.snapshot.cycleResults, cycle], error: cycle.failure ?? null };
    if (this.snapshot.continuous && this.snapshot.objects.some(o => o.status === "on-belt")) this.pendingContinuousCycle = true;
  }

  private refreshConfiguration() {
    const report = checkConfiguration(this.snapshot.joints, this.snapshot.obstacles);
    this.snapshot = { ...this.snapshot, minimumClearanceM: report.minimumClearance, trajectoryStatus: report.collision ? "collision" : "idle", trajectoryMessage: report.collision ? `Current robot intersects ${report.source}` : "No path planned" };
  }
}

export function runSingleCycle(strategy: PlanningStrategy, speed: number, acceleration: number, obstacles: Obstacle[], seed: number, initialJoints = HOME_JOINTS, pickPosition: Vec3 = [0.72, 0.215, 0.45], destination: Vec3 = [0.72, 0.17, -0.5]): CycleResult {
  const engine = new SimulationEngine();
  engine.snapshot = { ...makeInitialSnapshot(), joints: initialJoints, objects: makeObjects(), obstacles, speed, acceleration, strategy, cycleResults: [], containers: CONTAINERS.map(c => c.id === "red" ? { ...c, position: destination } : c) };
  // Reposition the trial's object deterministically while retaining the same target and destination across configurations.
  const trialObject = { ...engine.snapshot.objects[seed % engine.snapshot.objects.length], position: pickPosition, color: "red" as const };
  engine.snapshot.objects = [trialObject];
  engine.startCycle(strategy, trialObject.id, seed);
  return engine.runCycleToCompletion() ?? { id: 1, objectId: trialObject.id, strategy, success: false, completed: false, placementErrorMm: null, cycleTimeSec: 0, collisions: 0, minimumClearanceM: null, failure: "Cycle did not complete." };
}
