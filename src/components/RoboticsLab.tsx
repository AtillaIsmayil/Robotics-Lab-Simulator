"use client";

import { useEffect, useMemo, useRef, useState, type FormEvent, type ReactNode } from "react";
import { AnimatePresence, motion } from "framer-motion";
import {
  Activity, AlertTriangle, ArrowDownToLine, Atom, Bot, Boxes, Check, CheckCircle2,
  ChevronDown, Clock3, Crosshair, FlaskConical, Gauge, Grip, Layers3, MessageCircle,
  Pause, Play, RotateCcw, Send, Shield, SlidersHorizontal, Sparkles, Target, Waypoints, X,
} from "lucide-react";
import { Bar, BarChart, CartesianGrid, Cell, Legend, Line, LineChart, ReferenceLine, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import RobotScene from "@/components/RobotScene";
import { useLabStore, jointLimits, type Section } from "@/state/store";
import { forwardKinematics, MODEL } from "@/robotics/model";
import { length3, orientationDistance, sub3 } from "@/robotics/math";
import { answerEngineeringQuestion } from "@/assistant/localTutor";
import { compareConfigurations, type ExperimentConfiguration, type ExperimentRun } from "@/experiments/manager";
import type { JointVector, PlanningStrategy, Vec3 } from "@/robotics/types";

const sections: { id: Section; title: string; icon: typeof Bot }[] = [
  { id: "simulation", title: "Simulation", icon: Crosshair },
  { id: "configuration", title: "Robot configuration", icon: SlidersHorizontal },
  { id: "planning", title: "Motion planning", icon: Waypoints },
  { id: "experiments", title: "Experiment lab", icon: FlaskConical },
  { id: "analytics", title: "Analytics", icon: Activity },
];
const strategyNames: Record<PlanningStrategy, string> = { joint: "Joint space", cartesian: "Cartesian", rrt: "Collision aware" };
const strategyInfo: Record<PlanningStrategy, string> = {
  joint: "Interpolates joint coordinates with a verified sampled path.",
  cartesian: "Moves the tool through Cartesian waypoints using IK at each step.",
  rrt: "Seeded joint-space RRT with obstacle-aware edge checks.",
};
const fmt = (n: number | null | undefined, digits = 2) => n === null || n === undefined || !Number.isFinite(n) ? "—" : n.toFixed(digits);
const deg = (rad: number) => rad * 180 / Math.PI;
const angleText = (rad: number) => `${deg(rad).toFixed(1)}°`;
const colorFor: Record<string, string> = { joint: "#d99a63", cartesian: "#71c3b4", rrt: "#92a7fa", "config-a": "#d99a63", "config-b": "#71c3b4" };
const titleBySection: Record<Section, [string, string]> = {
  simulation: ["Workcell simulation", "Run a live pick-and-place cycle against the six-axis cell model."],
  configuration: ["Robot configuration", "Inspect joint limits, link dimensions, and the calculated end-effector pose."],
  planning: ["Motion planning", "Compare motion strategies and inspect paths against the current obstacle geometry."],
  experiments: ["Experiment lab", "Run repeatable batches with shared conditions and retain every measured trial."],
  analytics: ["Performance analytics", "Review placement, cycle time, and clearance using recorded simulation data."],
};

function orientationEuler(m: number[]) {
  const pitch = Math.asin(Math.max(-1, Math.min(1, -m[6])));
  const roll = Math.atan2(m[7], m[8]);
  const yaw = Math.atan2(m[3], m[0]);
  return [roll, pitch, yaw];
}

function Panel({ title, eyebrow, icon: Icon, action, children, className = "" }: { title: string; eyebrow?: string; icon?: typeof Bot; action?: ReactNode; children: ReactNode; className?: string }) {
  return <section className={`panel ${className}`}>
    <div className="panel-heading">
      <div className="panel-title-wrap">
        {Icon && <span className="panel-icon"><Icon size={15} /></span>}
        <div>{eyebrow && <div className="panel-eyebrow">{eyebrow}</div>}<h3>{title}</h3></div>
      </div>
      {action}
    </div>
    {children}
  </section>;
}

function StatusChip({ status, children }: { status: "green" | "amber" | "red" | "muted"; children: ReactNode }) {
  return <span className={`status-chip status-${status}`}><i />{children}</span>;
}

function SceneCard({ compact = false }: { compact?: boolean }) {
  const simulation = useLabStore(state => state.simulation);
  const camera = useLabStore(state => state.camera);
  const setCamera = useLabStore(state => state.setCamera);
  const phaseStatus = simulation.trajectoryStatus === "safe" ? "green" : simulation.trajectoryStatus === "warning" ? "amber" : simulation.trajectoryStatus === "collision" || simulation.trajectoryStatus === "failed" ? "red" : "muted";
  return <section className={`scene-card ${compact ? "scene-compact" : ""}`}>
    <div className="scene-header">
      <div className="scene-name"><span className="scene-live"><i /></span><div><strong>ROBOT CELL 01</strong><small>KINEMATIC WORKSPACE · METRIC</small></div></div>
      <div className="scene-header-right"><StatusChip status={phaseStatus}>{simulation.trajectoryStatus === "idle" ? "Path not planned" : simulation.trajectoryMessage}</StatusChip>
        <div className="camera-switch">{(["isometric", "front", "top"] as const).map(view => <button key={view} onClick={() => setCamera(view)} className={camera === view ? "selected" : ""}>{view}</button>)}</div>
      </div>
    </div>
    <div className="scene-canvas"><RobotScene />
      <div className="scene-overlay scene-overlay-left"><span>WORLD FRAME</span><b>X <em>RED</em> &nbsp; Y <em>GREEN</em> &nbsp; Z <em>BLUE</em></b><small>Orbit · pan · zoom</small></div>
      <div className="scene-overlay scene-overlay-right"><div><i className="legend-line safe-line" />Verified path</div><div><i className="legend-line warning-line" />Clearance warning</div><div><i className="legend-line collision-line" />Collision / failed path</div></div>
      {simulation.running && <div className="scene-motion"><span className="motion-pulse" />{simulation.currentPhase}<small>{simulation.activeObjectId ?? "TARGET MOVE"}</small></div>}
    </div>
    <div className="scene-footer"><span><i className="footer-dot" />WORLD XYZ · METERS / RADIANS</span><span>SIM TIME <b>{simulation.simulationTime.toFixed(2)} s</b></span><span>JOINTS <b>6 / 6 ACTIVE</b></span></div>
  </section>;
}

function ActionButton({ icon: Icon, children, onClick, tone = "secondary", disabled = false }: { icon?: typeof Play; children: ReactNode; onClick: () => void; tone?: "primary" | "secondary" | "danger" | "quiet"; disabled?: boolean }) {
  return <button className={`action-button button-${tone}`} onClick={onClick} disabled={disabled}>{Icon && <Icon size={15} />}{children}</button>;
}

function SelectControl({ value, onChange, options, className = "" }: { value: string; onChange: (value: string) => void; options: { value: string; label: string }[]; className?: string }) {
  return <div className={`select-wrap ${className}`}><select value={value} onChange={event => onChange(event.target.value)}>{options.map(option => <option key={option.value} value={option.value}>{option.label}</option>)}</select><ChevronDown size={13} /></div>;
}

function MeterRow({ label, value, unit }: { label: string; value: string; unit?: string }) {
  return <div className="meter-row"><span>{label}</span><strong>{value}<small>{unit}</small></strong></div>;
}

function JointControls({ compact = false }: { compact?: boolean }) {
  const joints = useLabStore(state => state.simulation.joints);
  const setJoint = useLabStore(state => state.setJoint);
  const labels = ["Base rotation", "Shoulder", "Elbow", "Wrist pitch", "Wrist yaw", "Wrist roll"];
  return <div className={`joint-controls ${compact ? "joint-controls-compact" : ""}`}>
    {joints.map((angle, index) => {
      const [min, max] = jointLimits[index];
      return <label className="joint-control" key={index}>
        <span className="joint-label"><b><i>{String(index + 1).padStart(2, "0")}</i>{labels[index]}</b><strong>{angleText(angle)}</strong></span>
        <input type="range" min={min} max={max} step="0.01" value={angle} disabled={useLabStore.getState().simulation.running} onChange={event => setJoint(index, Number(event.target.value))} style={{ "--slider-progress": `${(angle - min) / (max - min) * 100}%` } as React.CSSProperties} />
        <span className="joint-range"><small>{angleText(min)}</small><small>{angleText(max)}</small></span>
      </label>;
    })}
  </div>;
}

function TargetControls({ compact = false }: { compact?: boolean }) {
  const simulation = useLabStore(state => state.simulation);
  const setTarget = useLabStore(state => state.setTarget);
  const moveToTarget = useLabStore(state => state.moveToTarget);
  const setStrategy = useLabStore(state => state.setStrategy);
  const currentPosition = forwardKinematics(simulation.joints).pose.position;
  const targetError = length3(sub3(simulation.targetPose.position, currentPosition));
  const fields: { label: string; index: number; min: number; max: number; step: number }[] = [
    { label: "X", index: 0, min: -1.9, max: 1.9, step: 0.01 },
    { label: "Y", index: 1, min: 0.08, max: 1.8, step: 0.01 },
    { label: "Z", index: 2, min: -1.9, max: 1.9, step: 0.01 },
  ];
  return <div className={`target-controls ${compact ? "target-controls-compact" : ""}`}>
    <div className="coordinate-fields">{fields.map(field => <label className="coordinate-field" key={field.label}><span>{field.label}</span><div><input type="number" min={field.min} max={field.max} step={field.step} value={simulation.targetPose.position[field.index].toFixed(3)} onChange={e => {
      const next = [...simulation.targetPose.position] as Vec3; next[field.index] = Number(e.target.value); setTarget(next);
    }} /><small>m</small></div></label>)}</div>
    <div className="target-status"><span>IK POSITION ERROR</span><strong className={simulation.ikStatus && !simulation.ikStatus.success ? "text-red" : ""}>{(targetError * 1000).toFixed(1)} <small>mm</small></strong></div>
    {simulation.ikStatus?.success === false && <div className="error-note"><AlertTriangle size={14} />{simulation.ikStatus.reason ?? "Target did not converge"}</div>}
    <div className="target-actions"><SelectControl value={simulation.strategy} onChange={value => setStrategy(value as PlanningStrategy)} options={Object.entries(strategyNames).map(([value, label]) => ({ value, label }))} /><ActionButton icon={Target} onClick={moveToTarget} disabled={!simulation.targetJoints || simulation.running} tone="primary">Move to target</ActionButton></div>
  </div>;
}

function JointConfigurationPanel({ full = false }: { full?: boolean }) {
  const simulation = useLabStore(state => state.simulation);
  const reset = useLabStore(state => state.resetSimulation);
  const fk = forwardKinematics(simulation.joints);
  const angles = orientationEuler(fk.pose.orientation);
  return <div className="config-stack">
    <Panel title="Joint coordinates" eyebrow="MANIPULATOR · 6 REVOLUTE AXES" icon={SlidersHorizontal} action={<button className="icon-button" onClick={reset} title="Reset robot"><RotateCcw size={15} /></button>}>
      <JointControls compact={!full} />
      <div className="joint-footnote"><span>Unit <b>degrees</b></span><span>Limit enforcement <StatusChip status="green">ACTIVE</StatusChip></span></div>
    </Panel>
    <Panel title="End-effector target" eyebrow="INVERSE KINEMATICS" icon={Target}>
      <TargetControls compact={!full} />
    </Panel>
    {full && <Panel title="Link dimensions & limits" eyebrow="SIMPLIFIED SERIAL MODEL" icon={Layers3}>
      <div className="dimension-grid">{[
        ["Base height", MODEL.baseHeight], ["Shoulder offset", MODEL.shoulderOffset], ["Upper arm", MODEL.upperArm], ["Forearm", MODEL.forearm], ["Wrist link", MODEL.wristLink], ["Tool length", MODEL.toolLength],
      ].map(([label, value]) => <div className="dimension-cell" key={label}><span>{label}</span><b>{Number(value).toFixed(2)}<small> m</small></b></div>)}</div>
      <div className="model-note">Tool frame is at the gripper TCP. The wrist axes intersect at a shared pivot; gravity and actuator torque are outside this kinematic model.</div>
    </Panel>}
    <Panel title="Live tool pose" eyebrow="FORWARD KINEMATICS" icon={Crosshair}>
      <div className="pose-grid">
        {(["X", "Y", "Z"] as const).map((axis, i) => <div key={axis} className="pose-cell"><span>{axis}</span><b>{fk.pose.position[i].toFixed(3)}<small> m</small></b></div>)}
      </div>
      <div className="orientation-row"><span>ROLL / PITCH / YAW</span><strong>{angles.map(angle => `${deg(angle).toFixed(1)}°`).join("  /  ")}</strong></div>
      <div className="pose-foot"><span>Target error</span><b>{(length3(sub3(simulation.targetPose.position, fk.pose.position)) * 1000).toFixed(1)} mm</b><span className="divider" /><span>Orientation error</span><b>{(orientationDistance(simulation.targetPose.orientation, fk.pose.orientation) * 180 / Math.PI).toFixed(1)}°</b></div>
    </Panel>
  </div>;
}

function CycleControls() {
  const simulation = useLabStore(state => state.simulation);
  const start = useLabStore(state => state.startCycle);
  const pause = useLabStore(state => state.pause);
  const resume = useLabStore(state => state.resume);
  const reset = useLabStore(state => state.resetSimulation);
  const toggleGripper = useLabStore(state => state.toggleGripper);
  const setSpeed = useLabStore(state => state.setSpeed);
  const setAcceleration = useLabStore(state => state.setAcceleration);
  const runCycles = simulation.cycleResults.length;
  return <Panel title="Cell control" eyebrow="PICK · PLACE · RETURN HOME" icon={Bot}>
    <div className="main-controls">
      {!simulation.running && !simulation.paused ? <ActionButton icon={Play} onClick={() => start(false)} tone="primary">Execute one cycle</ActionButton>
        : simulation.paused ? <ActionButton icon={Play} onClick={resume} tone="primary">Resume cycle</ActionButton>
          : <ActionButton icon={Pause} onClick={pause} tone="primary">Pause simulation</ActionButton>}
      <div className="control-pair">
        {!simulation.continuous ? <ActionButton icon={Play} onClick={() => start(true)} disabled={simulation.running} tone="secondary">Run sequence</ActionButton>
          : <ActionButton icon={Pause} onClick={() => { const store = useLabStore.getState(); store.engine.setContinuous(false); useLabStore.setState({ simulation: store.engine.snapshot }); }} tone="secondary">Stop sequence</ActionButton>}
        <ActionButton icon={RotateCcw} onClick={reset} tone="quiet">Reset</ActionButton>
      </div>
      <ActionButton icon={Grip} onClick={toggleGripper} disabled={simulation.running} tone="quiet">{simulation.gripperOpen ? "Close gripper" : "Open gripper"}</ActionButton>
    </div>
    <div className="control-status"><span className={simulation.running ? "pulse-dot" : ""} />{simulation.currentPhase}<b>{runCycles} cycles</b></div>
    {simulation.error && <div className="error-note"><AlertTriangle size={14} />{simulation.error}</div>}
    <div className="slider-setting"><div><span>Joint speed scale</span><b>{simulation.speed.toFixed(2)}×</b></div><input type="range" min="0.25" max="2.5" step="0.05" value={simulation.speed} onChange={e => setSpeed(Number(e.target.value))} /></div>
    <div className="slider-setting"><div><span>Acceleration scale</span><b>{simulation.acceleration.toFixed(2)}×</b></div><input type="range" min="0.25" max="2.5" step="0.05" value={simulation.acceleration} onChange={e => setAcceleration(Number(e.target.value))} /></div>
  </Panel>;
}

function PerformanceMetrics() {
  const results = useLabStore(state => state.simulation.cycleResults);
  const completed = results.filter(r => r.completed);
  const errors = results.flatMap(r => r.placementErrorMm === null ? [] : [r.placementErrorMm]);
  const times = completed.map(r => r.cycleTimeSec);
  const collisions = completed.length ? completed.filter(r => r.collisions === 0).length / completed.length * 100 : null;
  const average = (values: number[]) => values.length ? values.reduce((a, b) => a + b, 0) / values.length : null;
  return <Panel title="Measured performance" eyebrow="LIVE TRIAL SUMMARY" icon={Gauge}>
    <div className="metric-columns">
      <Metric value={fmt(average(errors), 1)} unit="mm" label="Average placement error" icon={Crosshair} />
      <Metric value={fmt(average(times), 2)} unit="s" label="Average cycle time" icon={Clock3} />
      <Metric value={collisions === null ? "—" : collisions.toFixed(0)} unit="%" label="Collision-free cycles" icon={Shield} />
      <Metric value={`${completed.length}/${results.length || 0}`} unit="" label="Completed cycles" icon={CheckCircle2} />
    </div>
    <div className="metric-subgrid"><MeterRow label="Fastest completed" value={fmt(times.length ? Math.min(...times) : null)} unit="s" /><MeterRow label="Slowest completed" value={fmt(times.length ? Math.max(...times) : null)} unit="s" /><MeterRow label="Detected events" value={String(results.reduce((s, row) => s + row.collisions, 0))} /><MeterRow label="Current minimum clearance" value={fmt(useLabStore.getState().simulation.minimumClearanceM === Infinity ? null : useLabStore.getState().simulation.minimumClearanceM * 1000, 1)} unit="mm" /></div>
    {!results.length && <div className="no-data-note">Measurements appear after a cycle runs. Nothing is prefilled.</div>}
  </Panel>;
}

function Metric({ value, unit, label, icon: Icon }: { value: string; unit: string; label: string; icon: typeof Bot }) {
  return <div className="metric"><div className="metric-top"><Icon size={15} /><span>{label}</span></div><strong>{value}<small>{unit}</small></strong></div>;
}

function EventsPanel() {
  const events = useLabStore(state => state.simulation.collisionEvents);
  return <Panel title="Safety event log" eyebrow="SAMPLED COLLISION EVENTS" icon={Shield} action={<span className="plain-counter">{events.length} EVENT{events.length === 1 ? "" : "S"}</span>}>
    {events.length ? <div className="event-list">{events.slice(-4).reverse().map((event, i) => <div className="event-row" key={`${event.time}-${i}`}><span className="event-mark"><AlertTriangle size={13} /></span><div><b>{event.source}</b><small>Collision detected from geometric configuration check</small></div><time>{event.time.toFixed(2)} s</time></div>)}</div> : <div className="empty-log"><span><Shield size={18} /></span><div><b>No collisions detected</b><small>Events are recorded only after sampled geometry intersects.</small></div></div>}
  </Panel>;
}

function SimulationSection() {
  const sim = useLabStore(state => state.simulation);
  return <div className="workspace-grid">
    <div className="workspace-main"><SceneCard /><PerformanceMetrics /><EventsPanel /></div>
    <aside className="workspace-side"><CycleControls /><JointConfigurationPanel /><InventoryPanel sim={sim} /></aside>
  </div>;
}

function InventoryPanel({ sim }: { sim: ReturnType<typeof useLabStore.getState>["simulation"] }) {
  const queued = sim.objects.filter(o => o.status === "on-belt").length;
  const placed = sim.objects.filter(o => o.status === "placed").length;
  return <Panel title="Parts & destinations" eyebrow="COLOR SORTING CELL" icon={Boxes}>
    <div className="inventory-summary"><div><b>{queued.toString().padStart(2, "0")}</b><span>on conveyor</span></div><div><b>{placed.toString().padStart(2, "0")}</b><span>placed</span></div><div><b>{sim.objects.filter(o => o.status === "attached").length}</b><span>in gripper</span></div><div><b>{sim.objects.filter(o => o.status === "failed").length}</b><span>failed items</span></div></div>
    <div className="destination-list">{sim.containers.map(container => <div className="destination-row" key={container.id}><i style={{ backgroundColor: container.color }} /><span>{container.name}</span><b>{sim.objects.filter(o => o.status === "placed" && o.color === container.id).length} parts</b></div>)}</div>
  </Panel>;
}

function ConfigurationSection() {
  return <div className="workspace-grid config-workspace"><div className="workspace-main"><SceneCard /><KinematicNotes /></div><aside className="workspace-side"><JointConfigurationPanel full /></aside></div>;
}

function KinematicNotes() {
  const sim = useLabStore(state => state.simulation);
  const fk = forwardKinematics(sim.joints);
  return <div className="kinematic-strip"><div><span>TRANSFORM CHAIN</span><b>T₀₁ · T₁₂ · T₂₃ · T₃₄ · T₄₅ · T₅₆</b></div><div><span>TCP POSITION</span><b>{fk.pose.position.map(v => v.toFixed(3)).join(" , ")} m</b></div><div><span>LIMITS</span><b>Bounded revolute joints</b></div></div>;
}

function MotionPlanningSection() {
  const simulation = useLabStore(state => state.simulation);
  const setStrategy = useLabStore(state => state.setStrategy);
  const startCycle = useLabStore(state => state.startCycle);
  const toggleObstacles = useLabStore(state => state.toggleObstacles);
  const setObstacle = useLabStore(state => state.setObstacle);
  const obstaclesEnabled = simulation.obstacles.length > 0;
  return <div className="planning-layout">
    <div className="planning-scene"><SceneCard /><div className="path-readout"><div className="readout-item"><span>PLAN STATUS</span><b>{simulation.trajectoryStatus === "safe" ? "VERIFIED SAFE" : simulation.trajectoryStatus === "warning" ? "VERIFIED · LOW CLEARANCE" : simulation.trajectoryStatus === "collision" ? "COLLISION FOUND" : simulation.trajectoryStatus === "failed" ? "PLAN FAILED" : "NOT PLANNED"}</b></div><div className="readout-item"><span>MIN. CLEARANCE</span><b>{fmt(simulation.minimumClearanceM === Infinity ? null : simulation.minimumClearanceM * 1000, 1)} <small>mm</small></b></div><div className="readout-item"><span>COLLISION EVENTS</span><b>{simulation.collisionCount}</b></div><div className="readout-item"><span>STRATEGY</span><b>{strategyNames[simulation.strategy]}</b></div></div></div>
    <div className="planning-side">
      <Panel title="Select planner" eyebrow="TRAJECTORY STRATEGY" icon={Waypoints}>
        <div className="strategy-options">{(Object.keys(strategyNames) as PlanningStrategy[]).map(strategy => <button key={strategy} className={`strategy-option ${simulation.strategy === strategy ? "active" : ""}`} onClick={() => setStrategy(strategy)}><span className="strategy-check">{simulation.strategy === strategy && <Check size={13} />}</span><div><b>{strategyNames[strategy]}</b><small>{strategyInfo[strategy]}</small></div><i>{strategy === "joint" ? "01" : strategy === "cartesian" ? "02" : "03"}</i></button>)}</div>
        <ActionButton icon={Play} onClick={() => startCycle(false)} disabled={simulation.running} tone="primary">Plan & execute a sort cycle</ActionButton>
      </Panel>
      <Panel title="Obstacle geometry" eyebrow="LINK / WORKSPACE CHECKS" icon={Shield} action={<button className={`toggle-switch ${obstaclesEnabled ? "on" : ""}`} aria-label="Toggle obstacles" onClick={toggleObstacles}><i /></button>}>
        {obstaclesEnabled ? simulation.obstacles.map(obstacle => <div className="obstacle-controls" key={obstacle.id}><div className="obstacle-heading"><span className="obstacle-indicator" /><div><b>{obstacle.label}</b><small>{obstacle.kind === "sphere" ? `Sphere · r ${(obstacle.radius ?? 0).toFixed(2)} m` : "Axis-aligned box"}</small></div><span className="adjustable-label">ADJUSTABLE</span></div>
          <div className="obstacle-fields">{(["x", "y", "z"] as const).map(field => <label key={field}><span>{field.toUpperCase()}</span><input type="number" min={field === "y" ? 0.1 : -1.8} max={field === "y" ? 2 : 1.8} step="0.05" value={obstacle.position[field === "x" ? 0 : field === "y" ? 1 : 2].toFixed(2)} onChange={e => setObstacle(obstacle.id, field, Number(e.target.value))} /></label>)}</div>
        </div>) : <div className="obstacles-off"><span>Obstacle checks active</span><b>0 geometry objects</b><small>Toggle the safety mast on to inspect a constrained path.</small></div>}
        <div className="collision-legend"><div><i className="legend-line safe-line" /> Verified free <b>{simulation.trajectoryStatus === "safe" ? "YES" : "—"}</b></div><div><i className="legend-line warning-line" /> Elevated risk <b>{simulation.trajectoryStatus === "warning" ? "YES" : "—"}</b></div><div><i className="legend-line collision-line" /> Confirmed contact <b>{simulation.collisionCount}</b></div></div>
      </Panel>
      <EventsPanel />
    </div>
  </div>;
}

function ConfigCard({ config, index }: { config: ExperimentConfiguration; index: number }) {
  const update = useLabStore(state => state.updateExperimentConfig);
  const useCurrent = useLabStore(state => state.useCurrentJointsFor);
  const changeVector = (key: "pickPosition" | "destinationPosition", index: number, value: number) => {
    const current = [...config[key]] as Vec3; current[index] = value; update(config.id, { [key]: current } as Partial<ExperimentConfiguration>);
  };
  return <div className={`experiment-config config-${index === 0 ? "a" : "b"}`}>
    <div className="experiment-config-heading"><span>CONFIGURATION {index === 0 ? "A" : "B"}</span><b>{config.label.split("·")[1]?.trim()}</b></div>
    <label className="field-row"><span>Motion planning</span><SelectControl value={config.strategy} onChange={value => update(config.id, { strategy: value as PlanningStrategy })} options={Object.entries(strategyNames).map(([value, label]) => ({ value, label }))} /></label>
    <label className="field-row"><span>Speed scale <b>{config.speed.toFixed(2)}×</b></span><input type="range" min="0.25" max="2.5" step="0.05" value={config.speed} onChange={e => update(config.id, { speed: Number(e.target.value) })} /></label>
    <label className="field-row"><span>Acceleration scale <b>{config.acceleration.toFixed(2)}×</b></span><input type="range" min="0.25" max="2.5" step="0.05" value={config.acceleration} onChange={e => update(config.id, { acceleration: Number(e.target.value) })} /></label>
    <div className="field-group-label">PICK POSITION · m</div><div className="mini-coordinate-grid">{["X", "Y", "Z"].map((axis, i) => <label key={`pick-${axis}`}><span>{axis}</span><input type="number" step="0.01" value={config.pickPosition[i].toFixed(2)} onChange={e => changeVector("pickPosition", i, Number(e.target.value))} /></label>)}</div>
    <div className="field-group-label">DESTINATION · m</div><div className="mini-coordinate-grid">{["X", "Y", "Z"].map((axis, i) => <label key={`dest-${axis}`}><span>{axis}</span><input type="number" step="0.01" value={config.destinationPosition[i].toFixed(2)} onChange={e => changeVector("destinationPosition", i, Number(e.target.value))} /></label>)}</div>
    <button className="text-button" onClick={() => useCurrent(config.id)}><Crosshair size={13} /> Use current joint state as start pose</button>
    <div className="config-start-pose">q = {config.initialJoints.map(v => deg(v).toFixed(0)).join("°  ")}°</div>
  </div>;
}

function ExperimentSection() {
  const configs = useLabStore(state => state.experimentConfigs);
  const trialCount = useLabStore(state => state.trialCount);
  const setTrialCount = useLabStore(state => state.setTrialCount);
  const run = useLabStore(state => state.runExperiment);
  const busy = useLabStore(state => state.experimentBusy);
  const runs = useLabStore(state => state.experimentRuns);
  const clear = useLabStore(state => state.clearExperiments);
  const obstacles = useLabStore(state => state.simulation.obstacles);
  const latest = runs[runs.length - 1];
  const sharedConditions = JSON.stringify(configs[0]?.pickPosition) === JSON.stringify(configs[1]?.pickPosition) && JSON.stringify(configs[0]?.destinationPosition) === JSON.stringify(configs[1]?.destinationPosition) && JSON.stringify(configs[0]?.initialJoints) === JSON.stringify(configs[1]?.initialJoints);
  return <div className="experiment-page">
    <div className="experiment-intro"><div><div className="eyebrow"><FlaskConical size={14} /> REPEATABLE ENGINEERING STUDY</div><h2>Hold the workcell constant.<br /><em>Change one motion profile.</em></h2><p>Each trial starts from the configured joints, uses the configured pick and destination, current obstacle arrangement, and deterministic trial seed. Results are retained in this browser.</p></div>
      <div className="experiment-intro-art"><div className="orbit orbit-one" /><div className="orbit orbit-two" /><div className="experiment-orbit-icon"><Atom size={36} /></div><span className="orbit-node node-one" /><span className="orbit-node node-two" /><span className="orbit-node node-three" /></div>
    </div>
    <SceneCard compact />
    <Panel title="Compare configurations" eyebrow="CONTROLLED TRIAL SETUP" icon={SlidersHorizontal} action={<div className="condition-status"><i className={sharedConditions ? "condition-ok" : "condition-warn"} />{sharedConditions ? "SAME START & TARGET" : "START / TARGETS DIFFER"}</div>}>
      <div className="experiment-config-grid">{configs.map((config, index) => <ConfigCard key={config.id} config={config} index={index} />)}</div>
      <div className={`experiment-condition-note ${sharedConditions ? "" : "condition-note-warning"}`}><Shield size={14} /><span>{sharedConditions ? `Shared initial joints, pick and destination coordinates, obstacle arrangement, and ${trialCount} deterministic seeds per configuration.` : "The current configurations use different initial joints or target coordinates. Trials remain reproducible, but this batch compares multiple variables."}</span></div>
      <div className="experiment-run-row"><label><span>TRIALS / CONFIGURATION</span><SelectControl value={String(trialCount)} onChange={value => setTrialCount(Number(value))} options={[10, 20, 40].map(n => ({ value: String(n), label: `${n} trials` }))} /></label><div className="run-summary"><b>{trialCount * configs.length}</b><span>total runs · seed base 20261102</span></div><ActionButton icon={busy ? undefined : Play} onClick={() => void run()} disabled={busy} tone="primary">{busy ? "Running deterministic batch…" : "Run experiment batch"}</ActionButton></div>
    </Panel>
    {latest ? <LatestExperiment run={latest} onClear={clear} /> : <div className="empty-experiment"><div><FlaskConical size={21} /></div><h3>No experiment results yet</h3><p>Run 10, 20, or 40 trials per configuration. The table and charts will use the actual simulation outcomes.</p></div>}
  </div>;
}

function LatestExperiment({ run, onClear }: { run: ExperimentRun; onClear: () => void }) {
  const comparisons = compareConfigurations(run.summaries);
  const [exportUrl, setExportUrl] = useState("");
  const exportResults = () => {
    const blob = new Blob([JSON.stringify(run, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob); setExportUrl(url);
    const link = document.createElement("a"); link.href = url; link.download = `${run.id.toLowerCase()}-results.json`; link.click();
    setTimeout(() => { URL.revokeObjectURL(url); setExportUrl(""); }, 1500);
  };
  return <div className="results-stack">
    <div className="results-heading"><div><div className="eyebrow"><CheckCircle2 size={14} /> RECORDED EXPERIMENT</div><h3>{run.id}<small>{run.records.length} actual trial records · {new Date(run.startedAt).toLocaleString()}</small></h3></div><div className="results-actions"><ActionButton icon={ArrowDownToLine} onClick={exportResults} tone="quiet">Export JSON</ActionButton><ActionButton icon={RotateCcw} onClick={onClear} tone="quiet">Reset results</ActionButton></div></div>
    <div className="summary-comparison">{(["accuracy", "speed", "safety"] as const).map(key => <div key={key}><span>{key}</span><b>{comparisons[key]}</b></div>)}</div>
    <div className="summary-cards">{run.summaries.map(summary => <div className="summary-card" key={summary.id}><div className="summary-card-heading"><i style={{ background: colorFor[summary.id] }} /><b>{summary.label}</b><span>{summary.successful}/{summary.trials} safe complete</span></div><div className="summary-card-stats"><div><small>Avg placement</small><b>{fmt(summary.placementErrorMm.average, 1)}<i> mm</i></b></div><div><small>Avg cycle</small><b>{fmt(summary.cycleTimeSec.average)}<i> s</i></b></div><div><small>Colliding trials</small><b>{summary.failed ? run.records.filter(r => r.configurationId === summary.id && r.collisions > 0).length : 0}<i> / {summary.trials}</i></b></div><div><small>Min clearance</small><b>{fmt(summary.minimumClearanceMm.minimum, 1)}<i> mm</i></b></div></div></div>)}</div>
    <TrialTable run={run} />
  </div>;
}

function TrialTable({ run }: { run: ExperimentRun }) {
  return <Panel title="Trial-by-trial results" eyebrow="SUCCESS AND FAILURE RECORDS" icon={Activity} action={<span className="plain-counter">{run.records.length} ROWS</span>}>
    <div className="table-scroll"><table><thead><tr><th>Trial</th><th>Config</th><th>Strategy</th><th>Placement</th><th>Cycle time</th><th>Collisions</th><th>Min clearance</th><th>Outcome</th></tr></thead><tbody>
      {run.records.map((record, i) => <tr key={`${record.configurationId}-${record.trial}-${i}`}><td>{String(record.trial).padStart(2, "0")}<small>seed {record.seed}</small></td><td><span className={`config-tag ${record.configurationId}`}>{record.configurationId.at(-1)?.toUpperCase()}</span></td><td>{strategyNames[record.strategy]}</td><td>{fmt(record.placementErrorMm, 1)} <small>mm</small></td><td>{record.completed ? `${record.cycleTimeSec.toFixed(2)} s` : "—"}</td><td className={record.collisions ? "text-red" : ""}>{record.collisions}</td><td>{fmt(record.minimumClearanceM === null ? null : record.minimumClearanceM * 1000, 1)} <small>mm</small></td><td><span className={`trial-status ${record.success ? "trial-ok" : "trial-fail"}`}>{record.success ? "SAFE COMPLETE" : record.completed ? "COLLISION" : "FAILED"}</span>{record.failure && <small className="trial-failure">{record.failure}</small>}</td></tr>)}
    </tbody></table></div>
  </Panel>;
}

function AnalyticsSection() {
  const runs = useLabStore(state => state.experimentRuns);
  const [selectedRunId, setSelectedRunId] = useState("");
  const run = runs.find(item => item.id === selectedRunId) ?? runs[runs.length - 1];
  useEffect(() => { if (run) setSelectedRunId(run.id); }, [run?.id]);
  if (!run) return <div className="analytics-empty"><div className="empty-graphic"><Activity size={28} /></div><div className="eyebrow">ANALYTICS · NO DATA RECORDED</div><h2>Start with a measured run.</h2><p>Placement error, cycle time, collision frequency, and clearance charts appear here after you run an experiment batch. No sample or generated values are shown.</p><button className="action-button button-primary" onClick={() => useLabStore.getState().setSection("experiments")}><FlaskConical size={15} /> Open Experiment Lab</button></div>;
  const trialChart = Array.from({ length: run.trialsPerConfiguration }, (_, index) => {
    const configA = run.records.find(record => record.configurationId === "config-a" && record.trial === index + 1);
    const configB = run.records.find(record => record.configurationId === "config-b" && record.trial === index + 1);
    return { trial: index + 1, Aplacement: configA?.placementErrorMm ?? null, Bplacement: configB?.placementErrorMm ?? null, Acycle: configA?.completed ? configA.cycleTimeSec : null, Bcycle: configB?.completed ? configB.cycleTimeSec : null };
  });
  const summaryChart = run.summaries.map(summary => ({ name: summary.label, cycle: summary.cycleTimeSec.average, collisionRate: summary.trials ? summary.failed / summary.trials * 100 : 0, clearance: summary.minimumClearanceMm.average, placement: summary.placementErrorMm.average, id: summary.id }));
  return <div className="analytics-page">
    <div className="analytics-toolbar"><div><div className="eyebrow"><Activity size={14} /> RECORDED SIMULATION DATA</div><h2>Results across trials</h2></div><SelectControl value={run.id} onChange={setSelectedRunId} options={runs.map(item => ({ value: item.id, label: item.id }))} />
      <div className="analytics-run-meta"><span>{run.records.length} records</span><span>Seed {run.seed}</span><span>{new Date(run.startedAt).toLocaleDateString()}</span></div></div>
    <div className="analytics-kpis">{run.summaries.map(summary => <div key={summary.id} className="analytics-kpi"><i style={{ background: colorFor[summary.id] }} /><span>{summary.label}</span><b>{summary.successful}<small> / {summary.trials} collision-free</small></b><div>{fmt(summary.placementErrorMm.average, 1)} mm mean placement · {fmt(summary.cycleTimeSec.average)} s mean completed cycle</div></div>)}</div>
    <div className="chart-grid"><ChartCard title="Placement error" subtitle="Euclidean error at object release · mm"><ResponsiveContainer width="100%" height="100%"><LineChart data={trialChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" /><XAxis dataKey="trial" tick={{ fill: "#83919a", fontSize: 10 }} interval="preserveStartEnd" /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit=" mm" /><Tooltip contentStyle={tooltipStyle} formatter={(value: unknown, name: unknown) => typeof value === "number" ? [`${value.toFixed(2)} mm`, String(name)] : ["No release", String(name)]} /><Legend formatter={name => name === "Aplacement" ? "Configuration A" : "Configuration B"} /><ReferenceLine y={4} stroke="#718b82" strokeDasharray="4 4" /><Line dataKey="Aplacement" name="Aplacement" type="monotone" stroke="#d99a63" strokeWidth={2} dot={false} connectNulls={false} isAnimationActive={false} /><Line dataKey="Bplacement" name="Bplacement" type="monotone" stroke="#71c3b4" strokeWidth={2} dot={false} connectNulls={false} isAnimationActive={false} /></LineChart></ResponsiveContainer></ChartCard>
      <ChartCard title="Cycle time" subtitle="Simulation seconds · completed cycles"><ResponsiveContainer width="100%" height="100%"><LineChart data={trialChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" /><XAxis dataKey="trial" tick={{ fill: "#83919a", fontSize: 10 }} interval="preserveStartEnd" /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit=" s" /><Tooltip contentStyle={tooltipStyle} formatter={(value: unknown, name: unknown) => typeof value === "number" ? [`${value.toFixed(2)} s`, String(name)] : ["Not completed", String(name)]} /><Legend formatter={name => name === "Acycle" ? "Configuration A" : "Configuration B"} /><Line dataKey="Acycle" name="Acycle" type="monotone" stroke="#d99a63" strokeWidth={2} dot={false} connectNulls={false} isAnimationActive={false} /><Line dataKey="Bcycle" name="Bcycle" type="monotone" stroke="#71c3b4" strokeWidth={2} dot={false} connectNulls={false} isAnimationActive={false} /></LineChart></ResponsiveContainer></ChartCard>
      <ChartCard title="Average cycle time by configuration" subtitle="Mean time for completed operations · s"><ResponsiveContainer width="100%" height="100%"><BarChart data={summaryChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" vertical={false} /><XAxis dataKey="name" tick={{ fill: "#a4afb4", fontSize: 10 }} /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit=" s" /><Tooltip contentStyle={tooltipStyle} /><Bar dataKey="cycle" name="Average cycle (s)" radius={[4, 4, 0, 0]}>{summaryChart.map(row => <Cell key={row.id} fill={colorFor[row.id]} />)}</Bar></BarChart></ResponsiveContainer></ChartCard>
      <ChartCard title="Collision frequency" subtitle="Trials with detected collisions or planning failures · %"><ResponsiveContainer width="100%" height="100%"><BarChart data={summaryChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" vertical={false} /><XAxis dataKey="name" tick={{ fill: "#a4afb4", fontSize: 10 }} /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit="%" domain={[0, 100]} /><Tooltip contentStyle={tooltipStyle} formatter={(value: unknown) => typeof value === "number" ? [`${value.toFixed(1)}%`, "Failed trials"] : ["Unavailable", "Failed trials"]} /><Bar dataKey="collisionRate" name="Failed trials (%)" radius={[4, 4, 0, 0]}>{summaryChart.map(row => <Cell key={row.id} fill={row.collisionRate > 0 ? "#ed726a" : colorFor[row.id]} />)}</Bar></BarChart></ResponsiveContainer></ChartCard>
      <ChartCard title="Minimum obstacle clearance" subtitle="Mean of per-trial minimum sampled distance · mm"><ResponsiveContainer width="100%" height="100%"><BarChart data={summaryChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" vertical={false} /><XAxis dataKey="name" tick={{ fill: "#a4afb4", fontSize: 10 }} /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit=" mm" /><Tooltip contentStyle={tooltipStyle} formatter={(value: unknown) => typeof value === "number" ? [`${value.toFixed(1)} mm`, "Mean clearance"] : ["Unavailable", "Clearance"]} /><Bar dataKey="clearance" name="Mean clearance (mm)" radius={[4, 4, 0, 0]}>{summaryChart.map(row => <Cell key={row.id} fill={colorFor[row.id]} />)}</Bar></BarChart></ResponsiveContainer></ChartCard>
      <ChartCard title="Placement accuracy by configuration" subtitle="Average measured release error · mm"><ResponsiveContainer width="100%" height="100%"><BarChart data={summaryChart}><CartesianGrid strokeDasharray="3 4" stroke="#26343b" vertical={false} /><XAxis dataKey="name" tick={{ fill: "#a4afb4", fontSize: 10 }} /><YAxis tick={{ fill: "#83919a", fontSize: 10 }} unit=" mm" /><Tooltip contentStyle={tooltipStyle} /><Bar dataKey="placement" name="Average error (mm)" radius={[4, 4, 0, 0]}>{summaryChart.map(row => <Cell key={row.id} fill={colorFor[row.id]} />)}</Bar></BarChart></ResponsiveContainer></ChartCard>
    </div>
    <div className="tradeoff-callout"><div><Sparkles size={17} /><b>Measured trade-offs</b></div><p>Lowest placement error: <strong>{compareConfigurations(run.summaries).accuracy}</strong>. Shortest completed cycle: <strong>{compareConfigurations(run.summaries).speed}</strong>. Strongest clearance among zero-collision configurations: <strong>{compareConfigurations(run.summaries).safety}</strong>. Read these together; a faster profile can trade accuracy or clearance.</p></div>
    <TrialTable run={run} />
  </div>;
}

const tooltipStyle = { background: "#1b252b", border: "1px solid #34424a", borderRadius: "8px", color: "#e6ebed", fontSize: "12px" };
function ChartCard({ title, subtitle, children }: { title: string; subtitle: string; children: ReactNode }) {
  return <section className="chart-card"><div className="chart-heading"><div><h3>{title}</h3><small>{subtitle}</small></div><span>RECORDED</span></div><div className="chart-body">{children}</div></section>;
}

function AssistantDock() {
  const simulation = useLabStore(state => state.simulation);
  const runs = useLabStore(state => state.experimentRuns);
  const [open, setOpen] = useState(false);
  const [question, setQuestion] = useState("");
  const [messages, setMessages] = useState<{ role: "assistant" | "user"; text: string }[]>([{ role: "assistant", text: "I can explain the robot model or summarize the measurements from this cell. What would you like to inspect?" }]);
  const endRef = useRef<HTMLDivElement>(null);
  useEffect(() => { endRef.current?.scrollIntoView({ behavior: "smooth", block: "end" }); }, [messages, open]);
  const submit = (event: FormEvent) => {
    event.preventDefault(); const text = question.trim(); if (!text) return;
    setMessages(current => [...current, { role: "user", text }, { role: "assistant", text: answerEngineeringQuestion(text, simulation, runs) }]); setQuestion("");
  };
  return <div className="assistant-dock">
    <AnimatePresence>{open && <motion.section className="assistant-panel" initial={{ opacity: 0, y: 14, scale: 0.98 }} animate={{ opacity: 1, y: 0, scale: 1 }} exit={{ opacity: 0, y: 10, scale: 0.98 }} transition={{ duration: 0.18 }}>
      <div className="assistant-heading"><div className="assistant-avatar"><Bot size={18} /></div><div><b>Robotics engineering assistant</b><small><i /> LOCAL TUTOR · LIVE SIM STATE</small></div><button onClick={() => setOpen(false)} aria-label="Close assistant"><X size={16} /></button></div>
      <div className="assistant-context"><span>CONNECTED CONTEXT</span><b>{simulation.currentPhase}</b><small>{runs.length ? `${runs[runs.length - 1].id} · ${runs[runs.length - 1].records.length} saved trials` : "No recorded experiment results"}</small></div>
      <div className="assistant-messages">{messages.map((message, i) => <div className={`assistant-message ${message.role}`} key={`${message.role}-${i}`}><span>{message.role === "assistant" ? <Bot size={13} /> : "YOU"}</span><p>{message.text}</p></div>)}<div ref={endRef} /></div>
      <div className="suggested-questions">{["Explain inverse kinematics", "Why did a path take longer?"].map(prompt => <button key={prompt} onClick={() => setQuestion(prompt)}>{prompt}</button>)}</div>
      <form onSubmit={submit} className="assistant-input"><input value={question} onChange={e => setQuestion(e.target.value)} placeholder="Ask about this robot cell…" /><button aria-label="Send question" disabled={!question.trim()}><Send size={15} /></button></form>
      <div className="assistant-disclaimer">Local knowledge tutor. It reports only recorded simulation measurements.</div>
    </motion.section>}</AnimatePresence>
    <button className={`assistant-launch ${open ? "assistant-open" : ""}`} onClick={() => setOpen(current => !current)} aria-label={open ? "Close engineering assistant" : "Open engineering assistant"}>{open ? <X size={19} /> : <><MessageCircle size={18} /><span>Engineering assistant</span><i className="assistant-launch-spark"><Sparkles size={11} /></i></>}</button>
  </div>;
}

function ContentSection({ section }: { section: Section }) {
  return <AnimatePresence mode="wait"><motion.div key={section} className="section-content" initial={{ opacity: 0, y: 7 }} animate={{ opacity: 1, y: 0 }} exit={{ opacity: 0, y: -4 }} transition={{ duration: 0.16 }}>
    {section === "simulation" && <SimulationSection />}
    {section === "configuration" && <ConfigurationSection />}
    {section === "planning" && <MotionPlanningSection />}
    {section === "experiments" && <ExperimentSection />}
    {section === "analytics" && <AnalyticsSection />}
  </motion.div></AnimatePresence>;
}

export default function RoboticsLab() {
  const section = useLabStore(state => state.section);
  const setSection = useLabStore(state => state.setSection);
  const sim = useLabStore(state => state.simulation);
  const loadExperiments = useLabStore(state => state.loadExperiments);
  useEffect(() => { loadExperiments(); }, [loadExperiments]);
  const headerTime = useMemo(() => `${Math.floor(sim.simulationTime / 60).toString().padStart(2, "0")}:${Math.floor(sim.simulationTime % 60).toString().padStart(2, "0")}`, [sim.simulationTime]);
  return <main className="lab-shell">
    <header className="topbar"><div className="brand-lockup"><div className="brand-mark"><Atom size={22} strokeWidth={1.7} /></div><div><strong>ROBOTICS <em>LAB</em></strong><small>ENGINEERING SIMULATOR <i>v1.0</i></small></div></div>
      <nav className="primary-nav" aria-label="Primary sections">{sections.map(item => <button key={item.id} className={section === item.id ? "active" : ""} onClick={() => setSection(item.id)}><item.icon size={15} /><span>{item.title}</span></button>)}</nav>
      <div className="topbar-status"><span className={sim.running ? "live-pill running" : "live-pill"}><i />{sim.running ? "SIM RUNNING" : "ENGINE READY"}</span><span className="topbar-time"><Clock3 size={14} />{headerTime}</span><div className="user-mark">IL</div></div>
    </header>
    <div className="page-header"><div><div className="breadcrumbs">LABORATORY <span>/</span> {section.toUpperCase()}</div><h1>{titleBySection[section][0]}</h1><p>{titleBySection[section][1]}</p></div><div className="header-facts"><div><span>ACTIVE JOINTS</span><b>06 <small>/ 06</small></b></div><div><span>TRIAL RECORDS</span><b>{sim.cycleResults.length.toString().padStart(2, "0")}</b></div><div><span>COLLISIONS</span><b className={sim.collisionCount ? "text-red" : ""}>{sim.collisionCount.toString().padStart(2, "0")}</b></div></div></div>
    <div className="section-nav">{sections.map((item, i) => <button className={section === item.id ? "active" : ""} onClick={() => setSection(item.id)} key={item.id}><span>{String(i + 1).padStart(2, "0")}</span>{item.title}<i /></button>)}<div className="section-nav-spacer" /><span className="model-version"><span />MATH MODEL · 6R SERIAL</span></div>
    <ContentSection section={section} />
    <footer className="page-footer"><div><span className="footer-brand"><Atom size={15} /> ROBOTICS LAB</span><span>SIMULATION MODEL · METERS / RADIANS · FIXED STEP 1/120 s</span></div><span>VERCEL READY · LOCAL RESULTS STORED IN BROWSER</span></footer>
    <AssistantDock />
  </main>;
}
