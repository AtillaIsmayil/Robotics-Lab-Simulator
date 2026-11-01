# Robotics Lab development plan

## Goal

Build a deployable Next.js robotics engineering simulator whose displayed motion and measurements come from a deterministic six-joint model and recorded simulation runs.

## Architecture

- **Robotics core (`src/robotics`)**: units, joint limits, homogeneous transforms, forward kinematics, Jacobian, damped-least-squares inverse kinematics, and documented model assumptions. Keep this package free of React and Three.js.
- **Planning and safety (`src/robotics`)**: joint-space interpolation, Cartesian waypoint interpolation through the IK solver, deterministic joint-space RRT, link/obstacle and workspace collision checks, and trajectory validation.
- **Simulation (`src/simulation`)**: fixed-step clock, pick/place state machine, acceleration-limited path playback, gripper/object attachment, release placement, event log, and trial measurements. No UI-frame-count metrics.
- **Experiments (`src/experiments`)**: seeded, repeatable batches with shared initial conditions, stored per-trial outcomes, aggregates, configuration comparisons, and exportable results.
- **Application (`src/app`, `src/components`, `src/state`)**: App Router shell, client-only React Three Fiber viewport, controls, current state and metrics, charts, experiment lab, and a local engineering tutor that uses the actual state/results. A server API can be added only if a real configured provider is available.
- **Deployment**: Vercel-compatible Next.js build, documented environment variables, responsive layout, and clear failure states.

## Delivery phases

1. **Project foundation** — inspect workspace, create the Next.js/TypeScript configuration and dependency manifest, and capture this plan.
2. **Kinematics** — define the six-revolute-joint chain, coordinate convention and limits; implement and verify FK, geometric Jacobian, DLS IK, limit clamping, and unreachable-target diagnostics.
3. **Planning and collision** — implement all three strategies, simplified link capsules and obstacle/workspace checks, deterministic seeded RRT, path sampling/verification, and trajectory status.
4. **Simulation engine** — implement fixed-step motion with speed/acceleration limits, pick/attach/transport/release/home states, pause/reset/single-cycle controls, collision events, and data-derived accuracy/cycle-time metrics.
5. **Experiments and analysis** — run repeatable N-trial batches on matching conditions; retain successes and failures; calculate aggregates and render comparisons from recorded trials.
6. **Interactive application** — build the industrial lab viewport and five sections (Simulation, Robot Configuration, Motion Planning, Experiment Lab, Analytics), plus contextual tutor and accessible controls.
7. **Quality and deployment** — run unit/integration checks for core mathematics and workflows, run the production build, launch the app for a browser pass, correct defects, and document Vercel setup and model limitations.

## Engineering acceptance checks

- FK output agrees with the rendered link/joint frames and tool pose.
- IK reports convergence only when position and orientation errors meet tolerances; reachable and unreachable cases are distinct and joint limits are respected.
- Every advertised path is sampled and collision checked; no path is called safe without a successful verification result.
- An attached object follows the simulated tool pose and remains at the measured release pose.
- Cycle time uses simulation seconds; placement error uses actual released position; experiments store actual run results and deterministic seeds.
- RRT exhaustion, IK failure, collisions, and invalid targets are visible as failures instead of fabricated success metrics.
