"use client";

import { create } from "zustand";
import type { JointVector, Obstacle, PlanningStrategy, Vec3 } from "@/robotics/types";
import { MODEL, HOME_JOINTS } from "@/robotics/model";
import { defaultObstacles, SimulationEngine, type SimulationSnapshot } from "@/simulation/engine";
import { DEFAULT_CONFIGURATIONS, runExperiment, type ExperimentConfiguration, type ExperimentRun } from "@/experiments/manager";

export type Section = "simulation" | "configuration" | "planning" | "experiments" | "analytics";
type LabState = {
  engine: SimulationEngine;
  simulation: SimulationSnapshot;
  section: Section;
  camera: "isometric" | "front" | "top";
  experimentConfigs: ExperimentConfiguration[];
  trialCount: number;
  experimentRuns: ExperimentRun[];
  experimentBusy: boolean;
  tick: (delta: number) => void;
  setSection: (section: Section) => void;
  setCamera: (camera: "isometric" | "front" | "top") => void;
  setJoint: (index: number, radians: number) => void;
  setTarget: (position: Vec3) => void;
  moveToTarget: () => void;
  setStrategy: (strategy: PlanningStrategy) => void;
  setSpeed: (speed: number) => void;
  setAcceleration: (acceleration: number) => void;
  setObstacle: (id: string, field: "x" | "y" | "z", value: number) => void;
  toggleObstacles: () => void;
  startCycle: (continuous?: boolean) => void;
  pause: () => void;
  resume: () => void;
  resetSimulation: () => void;
  toggleGripper: () => void;
  setTrialCount: (count: number) => void;
  updateExperimentConfig: (id: string, patch: Partial<ExperimentConfiguration>) => void;
  useCurrentJointsFor: (id: string) => void;
  runExperiment: () => Promise<void>;
  clearExperiments: () => void;
  loadExperiments: () => void;
};

const engine = new SimulationEngine();
const persist = (runs: ExperimentRun[]) => {
  try { localStorage.setItem("robotics-lab-experiments-v1", JSON.stringify(runs)); } catch { /* Storage may be unavailable in private browsing. */ }
};

export const useLabStore = create<LabState>((set, get) => ({
  engine,
  simulation: engine.snapshot,
  section: "simulation",
  camera: "isometric",
  experimentConfigs: DEFAULT_CONFIGURATIONS,
  trialCount: 10,
  experimentRuns: [],
  experimentBusy: false,
  tick: delta => {
    const current = get();
    const simulation = current.engine.tick(delta);
    if (simulation !== current.simulation) set({ simulation });
  },
  setSection: section => set({ section }),
  setCamera: camera => set({ camera }),
  setJoint: (index, radians) => {
    const q = [...get().simulation.joints] as JointVector; q[index] = radians;
    get().engine.setJoints(q); set({ simulation: get().engine.snapshot });
  },
  setTarget: position => { get().engine.setTarget(position); set({ simulation: get().engine.snapshot }); },
  moveToTarget: () => { get().engine.moveToTarget(); set({ simulation: get().engine.snapshot }); },
  setStrategy: strategy => { get().engine.setStrategy(strategy); set({ simulation: get().engine.snapshot }); },
  setSpeed: speed => { get().engine.setSpeed(speed); set({ simulation: get().engine.snapshot }); },
  setAcceleration: acceleration => { get().engine.setAcceleration(acceleration); set({ simulation: get().engine.snapshot }); },
  setObstacle: (id, field, value) => {
    const obstacles = get().simulation.obstacles.map(obstacle => obstacle.id === id ? { ...obstacle, position: obstacle.position.map((v, i) => i === ({ x: 0, y: 1, z: 2 }[field]) ? value : v) as Vec3 } : obstacle);
    get().engine.setObstacles(obstacles); set({ simulation: get().engine.snapshot });
  },
  toggleObstacles: () => {
    const current = get().simulation.obstacles;
    const obstacles = current.length ? [] : get().engine.snapshot.obstacles.length ? get().engine.snapshot.obstacles : defaultObstacles();
    // Preserve a restorable default even after the visible array is empty.
    get().engine.setObstacles(obstacles); set({ simulation: get().engine.snapshot });
  },
  startCycle: continuous => {
    const core = get();
    core.engine.setContinuous(!!continuous);
    if (!continuous) core.engine.startCycle(core.simulation.strategy);
    set({ simulation: core.engine.snapshot });
  },
  pause: () => { get().engine.pause(); set({ simulation: get().engine.snapshot }); },
  resume: () => { get().engine.resume(); set({ simulation: get().engine.snapshot }); },
  resetSimulation: () => { get().engine.reset(); set({ simulation: get().engine.snapshot }); },
  toggleGripper: () => { const sim = get().simulation; if (sim.gripperOpen) get().engine.closeGripper(); else get().engine.openGripper(); set({ simulation: get().engine.snapshot }); },
  setTrialCount: trialCount => set({ trialCount }),
  updateExperimentConfig: (id, patch) => set({ experimentConfigs: get().experimentConfigs.map(c => c.id === id ? { ...c, ...patch } : c) }),
  useCurrentJointsFor: id => {
    const joints = [...get().simulation.joints] as JointVector;
    get().updateExperimentConfig(id, { initialJoints: joints });
  },
  runExperiment: async () => {
    if (get().experimentBusy) return;
    set({ experimentBusy: true });
    await new Promise(resolve => setTimeout(resolve, 30));
    const current = get();
    const run = runExperiment(current.experimentConfigs, current.trialCount, current.simulation.obstacles, 20261102);
    const experimentRuns = [...current.experimentRuns, run];
    persist(experimentRuns);
    set({ experimentRuns, experimentBusy: false });
  },
  clearExperiments: () => { persist([]); set({ experimentRuns: [] }); },
  loadExperiments: () => {
    try {
      const raw = localStorage.getItem("robotics-lab-experiments-v1");
      if (raw) set({ experimentRuns: JSON.parse(raw) as ExperimentRun[] });
    } catch { set({ experimentRuns: [] }); }
  },
}));

export const jointLimits = MODEL.jointLimits;
export const homeJoints = HOME_JOINTS;
