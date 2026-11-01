import type { ExperimentRun } from "@/experiments/manager";
import { compareConfigurations } from "@/experiments/manager";
import type { SimulationSnapshot } from "@/simulation/engine";
import { forwardKinematics } from "@/robotics/model";

const format = (value: number | null | undefined, digits = 2) => value == null || !Number.isFinite(value) ? "not available" : value.toFixed(digits);

export function answerEngineeringQuestion(question: string, simulation: SimulationSnapshot, runs: ExperimentRun[]) {
  const q = question.toLowerCase();
  const latest = runs[runs.length - 1];
  if (/forward kinematic|\bfk\b/.test(q)) {
    const p = simulation.joints.map(v => `${(v * 180 / Math.PI).toFixed(1)}°`).join(", ");
    const tool = forwardKinematics(simulation.joints).pose.position;
    return `Forward kinematics multiplies the six joint transforms from the base to the tool frame. The current joint angles are ${p}; the calculated tool position is X ${format(tool[0], 3)}, Y ${format(tool[1], 3)}, Z ${format(tool[2], 3)} m. The live workspace readout uses the FK result.`;
  }
  if (/inverse kinematic|\bik\b|joint angles/.test(q)) {
    const status = simulation.ikStatus;
    return status ? `The damped least-squares solver iteratively reduces Cartesian position and orientation error using the manipulator Jacobian. Its current result is ${status.success ? "converged" : "not converged"}: position error ${format(status.positionErrorMm, 1)} mm and orientation error ${format(status.orientationErrorDeg, 2)}°. ${status.reason ?? "The solution is within the configured tolerance."}` : "Set an end-effector target to run inverse kinematics. The solver will report convergence only when both position and orientation are within tolerance.";
  }
  if (/joint.space|cartesian.space|difference.*planning/.test(q)) return "Joint-space planning interpolates the six joint coordinates, so each actuator follows a direct angular path while the tool may curve through the workspace. Cartesian planning interpolates tool positions and solves IK at each waypoint, which makes the tool path more direct but can fail at unreachable or singular waypoints. RRT samples joint space and verifies candidate edges against the current obstacle model.";
  if (/collision|clearance|safe/.test(q)) {
    const event = simulation.collisionEvents.at(-1);
    return event ? `The most recent detected collision was with ${event.source} at simulation time ${event.time.toFixed(2)} s. Current collision count is ${simulation.collisionCount}; minimum sampled clearance is ${format(simulation.minimumClearanceM === Infinity ? null : simulation.minimumClearanceM * 1000, 1)} mm. The path label reflects sampled geometric checks.` : `No collision has been detected in the current run. The current minimum sampled clearance is ${format(simulation.minimumClearanceM === Infinity ? null : simulation.minimumClearanceM * 1000, 1)} mm. This is a geometric estimate from the simplified link and obstacle shapes, not a physical force or risk measurement.`;
  }
  if (/placement|accuracy|error/.test(q)) {
    if (!latest) return "No experiment has been recorded yet. Run a batch in Experiment Lab; placement error is measured from each object's actual release position to its intended container position.";
    const lines = latest.summaries.map(s => `${s.label}: ${format(s.placementErrorMm.average, 1)} mm average across measured releases (${s.successful}/${s.trials} cycles completed without collision or planning failure).`);
    return `Placement error is the Euclidean distance from the actual release position to the intended container center. Latest recorded batch: ${lines.join(" ")}`;
  }
  if (/best result|which configuration|compare|superior/.test(q)) {
    if (!latest) return "There are no recorded experiment results yet, so I cannot rank the configurations. Run the same trial count for each configuration in Experiment Lab and I’ll compare their measured accuracy, cycle time, collisions, and clearance.";
    const comparison = compareConfigurations(latest.summaries);
    return `Latest batch ${latest.id} trade-offs: lowest average placement error — ${comparison.accuracy}; shortest average completed cycle — ${comparison.speed}; strongest measured clearance among configurations with zero average collisions — ${comparison.safety}. These metrics can favor different configurations, so the result is not a universal ranking.`;
  }
  if (/cycle time|longer|speed/.test(q)) {
    if (latest) return `The latest recorded completed-cycle averages are: ${latest.summaries.map(s => `${s.label} ${format(s.cycleTimeSec.average, 2)} s`).join("; ")}. Cycle time uses fixed-step simulation seconds and includes return to the home pose. Motion speed and acceleration limits, path waypoint count, and planning strategy affect the result.`;
    return `The current cycle is ${simulation.running && simulation.cycleStartTime !== null ? `${format(simulation.simulationTime - simulation.cycleStartTime, 2)} s in progress` : "not running"}. Recorded cycle time uses simulation seconds from cycle start through the home return; run an experiment batch to compare configurations.`;
  }
  if (/elbow/.test(q)) return "The elbow joint rotates the forearm relative to the upper arm. In the Jacobian, its axis contributes a linear velocity term equal to axis × (tool position − elbow origin), so a small elbow change moves the end effector along an arc rather than a straight line.";
  if (/reduce.*error|improve.*accuracy/.test(q)) return "Use a Cartesian approach and retreat, lower the configured speed, and inspect IK position error before grasping. Compare those changes in Experiment Lab while keeping the same object, destination, obstacles, and seed; use the recorded release errors to see whether they help this model.";
  return "I can explain the FK and IK solvers, compare the three planning methods, inspect the latest collision and clearance data, or summarize recorded experiment results. My answers use this simplified six-joint model and its actual measurements.";
}
