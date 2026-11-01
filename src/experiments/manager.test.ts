import assert from "node:assert/strict";
import test from "node:test";
import { compareConfigurations, DEFAULT_CONFIGURATIONS, runExperiment } from "./manager";
import { defaultObstacles } from "@/simulation/engine";

test("experiment trials use repeatable seeds and store computed outcomes", () => {
  const configuration = [{ ...DEFAULT_CONFIGURATIONS[0], speed: 1.2, acceleration: 1.1 }];
  const first = runExperiment(configuration, 1, [], 777);
  const second = runExperiment(configuration, 1, [], 777);
  assert.equal(first.records.length, 1);
  assert.equal(first.records[0].seed, 777);
  assert.equal(first.records[0].completed, true, first.records[0].failure);
  assert.equal(second.records[0].placementErrorMm, first.records[0].placementErrorMm);
  assert.equal(second.records[0].cycleTimeSec, first.records[0].cycleTimeSec);
  assert.equal(second.records[0].collisions, first.records[0].collisions);
  assert.equal(first.summaries[0].trials, 1);
});

test("the controlled Cartesian sorting profile completes a reachable placement", () => {
  const run = runExperiment([DEFAULT_CONFIGURATIONS[1]], 1, defaultObstacles(), 31415);
  assert.equal(run.records.length, 1);
  assert.equal(run.records[0].completed, true, run.records[0].failure);
  assert.equal(run.records[0].success, true, run.records[0].failure);
  assert.ok(run.records[0].placementErrorMm !== null);
});

test("configuration comparison treats sub-display differences as comparable", () => {
  const run = runExperiment(DEFAULT_CONFIGURATIONS, 1, defaultObstacles(), 27182);
  const comparison = compareConfigurations(run.summaries);
  assert.equal(comparison.accuracy, "Comparable");
  assert.equal(comparison.speed, DEFAULT_CONFIGURATIONS[0].label);
  assert.equal(comparison.safety, "Comparable");
});
