# Multi-Robot Fleet Manager | MATLAB

A MATLAB App Designer simulation for **multi-robot path planning, conflict monitoring, and motion analysis** on grid-based maps.

This project explores how a fleet of mobile robots can plan routes through obstacles, encounter movement conflicts, and be monitored through interactive visualizations. It combines a custom **A\*** search implementation, **breadth-first search (BFS)** for map connectivity, and differential-drive velocity calculations.

## Highlights

- **10-robot simulation** on a 50 × 50 occupancy grid.
- **Procedurally generated obstacles:** rectangular, L-shaped, and circular shapes (approximately 22% target occupancy before connectivity cleanup).
- **Connectivity-aware maps:** custom BFS retains the largest connected free-space component.
- **A\* path planning:** 4-connected grid movement with Manhattan-distance heuristic.
- **Conflict monitoring:** detects same-cell destination conflicts and head-on position swaps; uses a reactive index-based waiting rule.
- **Two scenarios:** random obstacle map with 10 robots and a two-robot narrow-corridor case.
- **Motion analytics:** estimates linear/angular velocity and left/right wheel velocities from successive grid positions.
- **Visualization:** planned paths, actual robot trajectories, conflict arrows, progress indicators, and post-simulation velocity plots.

## Technology

- MATLAB
- MATLAB App Designer (`.mlapp`)
- A\* search, BFS, occupancy grids
- Multi-robot simulation and discrete conflict handling
- Differential-drive kinematic analysis

## How it works

1. Generate a 50 × 50 binary occupancy grid; occupied cells represent obstacles.
2. Use BFS to retain the largest connected traversable region.
3. Select start and target positions for 10 robots (with a minimum start–goal separation).
4. Run A\* independently for each robot to obtain a path around static obstacles.
5. At each simulation step, evaluate the next grid cell. When target-cell or swap conflicts arise, apply a reactive waiting rule and display swap-conflict arrows.
6. Update robot positions, trace their trajectories, and calculate velocity values from successive positions.

### Core algorithms

| Component | Implementation |
| --- | --- |
| Global path planning | Custom A\* with Manhattan heuristic and 4-direction neighbors |
| Traversable-area filtering | Custom BFS without Image Processing Toolbox |
| Cell conflicts | Detects robots attempting to enter the same next cell |
| Swap conflicts | Detects two robots proposing to exchange positions |
| Reactive response | Delays a higher-index robot in detected pairwise conflicts |
| Velocity calculation | `v = hypot(dx, dy) / dt`, `ω = Δθ / dt` |
| Wheel-speed estimates | `vL = v − ωL/2`, `vR = v + ωL/2` |

The simulation code uses `dt = 0.05` and wheel separation `L = 0.5` in its velocity calculations. Graphs are provided for up to the first three robots.

## Run the application

1. Open MATLAB with support for **App Designer**.
2. Open [`app/FleetManager.mlapp`](app/FleetManager.mlapp).
3. Run the app and start the simulation through its UI.
4. Explore the random-map and narrow-corridor modes (as available from the app controls).

The provided source reference in [`kaynakkodlar.txt`](kaynakkodlar.txt) contains the main simulation methods. The simulation entry point is `runFleetDemo(app, mode)`, where `mode` supports `"random"` and `"narrow"`.

> Note: This repository has not been validated here against a specific MATLAB release. The `.mlapp` file is the primary runnable application; the text file is included for code inspection.

## Demo and project materials

- [Recorded demo (MKV)](2026-01-03%2004-42-56.mkv)
- [Project report (DOCX)](RaporFleetManager.docx)
- [Test visuals (DOCX)](TestG%C3%B6rselleri.docx)

## Scope and limitations

This project is a **grid-based research/learning simulation**, not a validated autonomous-driving or real-robot motion controller.

- Paths are planned **independently** for individual robots; this is not an optimal joint multi-agent pathfinding solver.
- The waiting policy detects and responds to some pairwise conflicts, but **does not guarantee deadlock-free or collision-free movement in all cases**.
- Robot positions advance discretely between cells; wheel and angular speeds are **derived for analysis**, rather than used to integrate continuous physical dynamics.
- Start/goal selection enforces a minimum separation per robot but does not globally guarantee unique positions across the fleet.

## Possible next steps

- Reservation-table or time-expanded A\* planning for conflict-free scheduling.
- Robust swap and occupied-cell resolution with replanning.
- Reproducible benchmark scenarios and automated tests.
- Continuous differential-drive motion integration and physical constraints.
- Performance metrics such as completion rate, makespan, path length, and conflict counts.

---

**Author:** [Sema Akyavuz](https://github.com/semaakyavuz)
