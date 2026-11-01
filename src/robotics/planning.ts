import type { JointVector, Obstacle, Pose, PlanningStrategy, Trajectory } from "./types";
import { forwardKinematics, MODEL } from "./model";
import { clampJoints, interpolateOrientation, jointDistance, lerp3, lerpJoints } from "./math";
import { inverseKinematics } from "./kinematics";
import { verifyPath } from "./collision";

const positionsOf = (configurations: JointVector[]) => configurations.map(q => forwardKinematics(q).pose.position);
const failed = (strategy: PlanningStrategy, reason: string, configurations: JointVector[] = []): Trajectory => ({ success: false, strategy, configurations, positions: positionsOf(configurations), verified: false, collision: false, minimumClearance: 0, reason });
const seededRandom = (seed: number) => {
  let s = seed >>> 0;
  return () => { s = (s + 0x6D2B79F5) | 0; let t = Math.imul(s ^ (s >>> 15), 1 | s); t ^= t + Math.imul(t ^ (t >>> 7), 61 | t); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
};

function densify(path: JointVector[], resolution = 0.16) {
  if (path.length < 2) return path;
  const out: JointVector[] = [path[0]];
  for (let i = 1; i < path.length; i++) {
    const steps = Math.max(1, Math.ceil(jointDistance(path[i - 1], path[i]) / resolution));
    for (let s = 1; s <= steps; s++) out.push(lerpJoints(path[i - 1], path[i], s / steps));
  }
  return out;
}

function mirrorElbow(q: JointVector): JointVector {
  const result = [...q] as JointVector;
  const planarSum = q[1] + q[2] + q[3];
  result[1] = -q[1];
  result[2] = -q[2];
  result[3] = planarSum - result[1] - result[2];
  return clampJoints(result, MODEL.jointLimits);
}

function uniqueSeeds(seeds: JointVector[]) {
  const result: JointVector[] = [];
  for (const seed of seeds) if (!result.some(existing => jointDistance(existing, seed) < 1e-5)) result.push(seed);
  return result;
}

function solveCandidates(target: Pose, seeds: JointVector[], preferred: JointVector, maxIterations = 240) {
  const results = uniqueSeeds(seeds).map(seed => inverseKinematics(target, seed, maxIterations));
  results.sort((a, b) => {
    if (a.success !== b.success) return a.success ? -1 : 1;
    const scoreA = a.positionError + a.orientationError * 0.22, scoreB = b.positionError + b.orientationError * 0.22;
    return a.success && b.success ? jointDistance(preferred, a.joints) - jointDistance(preferred, b.joints) : scoreA - scoreB;
  });
  return results;
}

function jointPlan(start: JointVector, target: Pose, obstacles: Obstacle[]): Trajectory {
  const results = solveCandidates(target, [start, mirrorElbow(start)], start);
  const valid = results.filter(result => result.success);
  if (!valid.length) { const ik = results[0]; return failed("joint", `IK failed: ${ik.reason} Position error ${(ik.positionError * 1000).toFixed(1)} mm.`); }
  let collisionPath: Trajectory | null = null;
  for (const ik of valid) {
    const trajectory = finish("joint", densify([start, ik.joints]), obstacles);
    if (trajectory.success) return trajectory;
    if (trajectory.collision) collisionPath = trajectory;
  }
  return collisionPath ?? failed("joint", "No IK branch produced a valid joint-space trajectory.");
}

function cartesianPlan(start: JointVector, target: Pose, obstacles: Obstacle[]): Trajectory {
  const startPose = forwardKinematics(start).pose;
  const endpoints = solveCandidates(target, [start, mirrorElbow(start)], start).filter(result => result.success);
  if (!endpoints.length) return failed("cartesian", "IK could not find a joint-limited solution for the Cartesian endpoint.");
  let collisionPath: Trajectory | null = null;
  for (const endpoint of endpoints) {
    const configurations: JointVector[] = [start];
    let current = start, waypointFailure = "";
    for (let i = 1; i <= 18; i++) {
      const t = i / 18;
      if (i === 18) { configurations.push(endpoint.joints); current = endpoint.joints; continue; }
      const pose: Pose = { position: lerp3(startPose.position, target.position, t), orientation: interpolateOrientation(startPose.orientation, target.orientation, t) };
      const hint = lerpJoints(start, endpoint.joints, t);
      const iks = solveCandidates(pose, [current, hint, mirrorElbow(current)], current, 240);
      const ik = iks.find(result => result.success);
      if (!ik) { waypointFailure = `Cartesian waypoint ${i}/18 did not converge (${(iks[0].positionError * 1000).toFixed(1)} mm position error).`; break; }
      configurations.push(ik.joints); current = ik.joints;
    }
    if (waypointFailure) continue;
    const trajectory = finish("cartesian", configurations, obstacles);
    if (trajectory.success) return trajectory;
    if (trajectory.collision) collisionPath = trajectory;
  }
  return collisionPath ?? failed("cartesian", "No continuous IK branch converged along all Cartesian waypoints.");
}

type TreeNode = { q: JointVector; parent: number };
function rrtPlan(start: JointVector, goal: JointVector, obstacles: Obstacle[], seed: number, maxNodes = 720): JointVector[] | null {
  const random = seededRandom(seed);
  const tree: TreeNode[] = [{ q: start, parent: -1 }];
  const extend = (nodes: TreeNode[], target: JointVector) => {
    let nearest = 0, distance = jointDistance(nodes[0].q, target);
    for (let i = 1; i < nodes.length; i++) { const d = jointDistance(nodes[i].q, target); if (d < distance) { nearest = i; distance = d; } }
    const from = nodes[nearest].q;
    const step = Math.min(0.42, distance);
    const candidate = clampJoints(from.map((v, i) => v + (target[i] - v) * (step / (distance || 1))) as JointVector, MODEL.jointLimits);
    if (verifyPath([from, candidate], obstacles).collision) return null;
    nodes.push({ q: candidate, parent: nearest });
    return nodes.length - 1;
  };
  for (let i = 0; i < maxNodes; i++) {
    const sample = i % 6 === 0 ? goal : MODEL.jointLimits.map(([lo, hi]) => lo + random() * (hi - lo)) as JointVector;
    const index = extend(tree, sample);
    if (index === null) continue;
    if (jointDistance(tree[index].q, goal) < 0.34 && !verifyPath([tree[index].q, goal], obstacles).collision) {
      const chain: JointVector[] = [goal]; let cursor = index;
      while (cursor >= 0) { chain.push(tree[cursor].q); cursor = tree[cursor].parent; }
      chain.reverse();
      return shortcut(chain, obstacles);
    }
  }
  return null;
}
function shortcut(path: JointVector[], obstacles: Obstacle[]) {
  let out = [...path];
  for (let i = 0; i < out.length - 2; i++) for (let j = out.length - 1; j > i + 1; j--) if (!verifyPath([out[i], out[j]], obstacles).collision) { out = [...out.slice(0, i + 1), ...out.slice(j)]; break; }
  return densify(out);
}

function finish(strategy: PlanningStrategy, configurations: JointVector[], obstacles: Obstacle[]): Trajectory {
  const report = verifyPath(configurations, obstacles);
  if (report.collision) return { success: false, strategy, configurations, positions: positionsOf(configurations), verified: true, collision: true, minimumClearance: report.minimumClearance, reason: `Path collision detected at ${report.source ?? "an obstacle"}.` };
  return { success: true, strategy, configurations, positions: positionsOf(configurations), verified: true, collision: false, minimumClearance: report.minimumClearance, warning: report.minimumClearance < 0.08 ? "Verified path has less than 80 mm clearance." : undefined };
}

export function planMotion(start: JointVector, target: Pose, strategy: PlanningStrategy, obstacles: Obstacle[], seed = 41): Trajectory {
  if (strategy === "joint") return jointPlan(start, target, obstacles);
  if (strategy === "cartesian") return cartesianPlan(start, target, obstacles);
  const endpoints = solveCandidates(target, [start, mirrorElbow(start)], start).filter(result => result.success);
  if (!endpoints.length) return failed("rrt", "IK could not find a joint-limited goal configuration.");
  if (verifyPath([start], obstacles).collision) return failed("rrt", "The initial configuration is in collision.", [start]);
  let collisionPath: Trajectory | null = null;
  for (let i = 0; i < endpoints.length; i++) {
    const goal = endpoints[i].joints;
    if (verifyPath([goal], obstacles).collision) continue;
    const configurations = rrtPlan(start, goal, obstacles, seed + i * 7919);
    if (!configurations) continue;
    const trajectory = finish("rrt", configurations, obstacles);
    if (trajectory.success) return trajectory;
    if (trajectory.collision) collisionPath = trajectory;
  }
  return collisionPath ?? failed("rrt", "RRT search limit reached without a verified path.");
}
