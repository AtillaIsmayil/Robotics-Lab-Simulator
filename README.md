# Robotics Lab — Interactive 6-DOF Sorting Simulator

A Next.js App Router engineering simulator for six-axis kinematics, IK-based sorting motion, geometric collision checking, repeated experiments, and recorded performance analysis.

## Run locally

```bash
npm install
npm run dev
```

Open `http://localhost:3000`. Use Node.js 20.9 or newer. No environment variables or external services are required; the engineering tutor runs locally and reads the current simulator and experiment records.

## Engineering model

World axes are X right, Y up, and Z toward the operator. Lengths are meters and joint angles are radians. The six revolute axes are base Y, shoulder Z, elbow Z, wrist pitch Z, wrist yaw Y, and wrist roll X. The simplified arm uses a shoulder offset and two planar arm links followed by a three-axis wrist. It is a kinematic model rather than a vendor robot or torque/dynamics model.

The tool pose is calculated by multiplying homogeneous transforms:

```text
T₀₆ = Trans(0, H, 0) · Ry(q₁) · Trans(0, S, 0)
       · Rz(q₂) · Trans(L₁, 0, 0)
       · Rz(q₃) · Trans(L₂, 0, 0)
       · Rz(q₄) · Trans(L₃, 0, 0)
       · Ry(q₅) · Rx(q₆) · Trans(Ltool, 0, 0)
```

Inverse kinematics uses a geometric Jacobian and damped least squares. It clamps each iterate to the configured limits, limits each update, and reports convergence only when position error is at most 4 mm and orientation error is at most 0.025 rad. A failed solve includes its remaining error and a reason.

Motion uses a 1/120 s fixed simulation step. Joint paths and Cartesian IK waypoints are sampled for link-versus-obstacle and workspace-boundary checks. The collision-aware option uses a seeded joint-space RRT with bounded search and verifies its returned path. Link capsules are approximated as straight segments with radii; obstacles are spheres or axis-aligned boxes. Self-collision, force, inertia, motor torque, and contact dynamics are not modeled. Clearance is geometric distance in this simplified model.

Object attachment preserves a tool-local offset. Placement error is measured from the actual release position to the intended bin target. Cycle time uses simulation time from the cycle start through the return to the home tool pose. Experiment records preserve per-trial completion, collision, clearance, and planning outcome; the batch runner uses the same seed list and condition fields across configurations.

## Sections

- **Simulation** — live 3D cell, six joint sliders, target IK, pick-and-place controls, cycle metrics, and collision events.
- **Robot configuration** — link dimensions, joint limits, target pose, and live FK pose.
- **Motion planning** — joint-space, Cartesian-space, and seeded collision-aware planning with editable obstacle geometry.
- **Experiment lab** — 10, 20, or 40 trials per configuration, deterministic seeds, a result table, and JSON export.
- **Analytics** — charts and trade-off summaries calculated from saved experiment records.

Experiment records are stored in browser local storage. Export JSON to preserve or move a batch. Resetting simulation state does not erase experiment records; use the Experiment Lab reset control to clear them.

## Deploy to Vercel

1. Push this project to a Git repository.
2. Import the repository in Vercel and keep the default Next.js framework settings.
3. Deploy. There are no required environment variables.

Three.js is loaded client-side, and the application is compatible with Vercel's standard Next.js build and hosting flow.
