import type { Obstacle, PlanningStrategy, Vec3 } from "@/robotics/types";
import { runSingleCycle, type CycleResult } from "@/simulation/engine";

export type ExperimentConfiguration = {
  id: string;
  label: string;
  strategy: PlanningStrategy;
  speed: number;
  acceleration: number;
  initialJoints: [number, number, number, number, number, number];
  pickPosition: Vec3;
  destinationPosition: Vec3;
};
export type TrialRecord = CycleResult & { configurationId: string; trial: number; seed: number };
export type MetricSummary = { average: number | null; minimum: number | null; maximum: number | null };
export type ConfigurationSummary = {
  id: string; label: string; strategy: PlanningStrategy; trials: number; successful: number; failed: number;
  placementErrorMm: MetricSummary; cycleTimeSec: MetricSummary; collisionsPerTrial: MetricSummary; minimumClearanceMm: MetricSummary;
};
export type ExperimentRun = { id: string; startedAt: string; seed: number; trialsPerConfiguration: number; records: TrialRecord[]; summaries: ConfigurationSummary[] };

export const DEFAULT_CONFIGURATIONS: ExperimentConfiguration[] = [
  { id: "config-a", label: "A · Direct / fast", strategy: "joint", speed: 1.65, acceleration: 1.45, initialJoints: [0, 0.48, -1.05, 0.55, 0.2, 0], pickPosition: [0.72, 0.215, 0.45], destinationPosition: [0.72, 0.17, -0.5] },
  { id: "config-b", label: "B · Cartesian / controlled", strategy: "cartesian", speed: 0.85, acceleration: 0.75, initialJoints: [0, 0.48, -1.05, 0.55, 0.2, 0], pickPosition: [0.72, 0.215, 0.45], destinationPosition: [0.72, 0.17, -0.5] },
];

const summary = (values: number[]): MetricSummary => values.length ? {
  average: values.reduce((a, b) => a + b, 0) / values.length, minimum: Math.min(...values), maximum: Math.max(...values),
} : { average: null, minimum: null, maximum: null };

export function runExperiment(configurations: ExperimentConfiguration[], trialsPerConfiguration: number, obstacles: Obstacle[], seed = 20261102): ExperimentRun {
  const n = Math.max(1, Math.min(40, Math.round(trialsPerConfiguration)));
  const records: TrialRecord[] = [];
  for (const configuration of configurations) {
    for (let trial = 0; trial < n; trial++) {
      const trialSeed = (seed + trial * 7919) >>> 0;
      const result = runSingleCycle(configuration.strategy, configuration.speed, configuration.acceleration, obstacles, trialSeed, configuration.initialJoints, configuration.pickPosition, configuration.destinationPosition);
      records.push({ ...result, configurationId: configuration.id, trial: trial + 1, seed: trialSeed });
    }
  }
  const summaries = configurations.map(configuration => {
    const rows = records.filter(r => r.configurationId === configuration.id);
    return {
      id: configuration.id, label: configuration.label, strategy: configuration.strategy, trials: rows.length,
      successful: rows.filter(r => r.success).length, failed: rows.filter(r => !r.success).length,
      placementErrorMm: summary(rows.flatMap(r => r.placementErrorMm === null ? [] : [r.placementErrorMm])),
      cycleTimeSec: summary(rows.filter(r => r.completed).map(r => r.cycleTimeSec)),
      collisionsPerTrial: summary(rows.map(r => r.collisions)),
      minimumClearanceMm: summary(rows.flatMap(r => r.minimumClearanceM === null ? [] : [r.minimumClearanceM * 1000])),
    } satisfies ConfigurationSummary;
  });
  return { id: `EXP-${seed.toString(36).toUpperCase()}`, startedAt: new Date().toISOString(), seed, trialsPerConfiguration: n, records, summaries };
}

export function compareConfigurations(summaries: ConfigurationSummary[]) {
  const populated = summaries.filter(s => s.successful > 0);
  if (populated.length < 2) return { accuracy: "Insufficient successful placements", speed: "Insufficient completed cycles", safety: "Insufficient trial data" };
  const best = (metric: (s: ConfigurationSummary) => number | null, direction: "min" | "max", tolerance: number) => {
    const rows = populated.filter(s => metric(s) !== null).sort((a, b) => direction === "min" ? metric(a)! - metric(b)! : metric(b)! - metric(a)!);
    if (!rows.length) return "No comparable data";
    if (rows.length > 1 && Math.abs(metric(rows[0])! - metric(rows[1])!) <= tolerance) return "Comparable";
    return rows[0].label;
  };
  return {
    accuracy: best(s => s.placementErrorMm.average, "min", 0.05),
    speed: best(s => s.cycleTimeSec.average, "min", 0.05),
    safety: best(s => s.collisionsPerTrial.average === 0 ? s.minimumClearanceMm.average : null, "max", 1),
  };
}
