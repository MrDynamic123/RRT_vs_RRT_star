# Phase 2 implementation plan

## Milestone 2.1 inspection

The current planning pipeline runs from the Canvas editor through Flask's
`POST /api/plan` endpoint to the C executable. Both planners share the point
and edge collision routines. The implementation already supports circles and
axis-aligned rectangles. The README's circle-only description predates that
support. The browser renders the tree, replays planning events, and displays
the successful path. Simulation should consume the original logical map and
ordered path from this pipeline.

The local Jazzy setup exposes ROS 2 and Gazebo Sim 8.11.0. Colcon and the
ros_gz_bridge and ros_gz_sim packages are installed. The existing C tests
passed when compiled from source with the Makefile's C11 warning flags.
This baseline covers geometry, obstacle intersections, tree/path extraction,
and successful runs of both planners. Live transport and robot physics are
scheduled for the following milestones.

## Implementation and review sequence

1. Build the rover under `ros2_ws/src/rrt_description/models/rrt_rover/`.
   Install its SDF and model.config with ament_cmake. Place the empty test
   world in `ros2_ws/src/rrt_gazebo/worlds/`. Check the axle frame, inertia,
   passive swivel and wheel joints, then test stability, signed motion,
   curved motion and stopping against simulated ground truth.
2. Add `rrt_gazebo/launch/simulation.launch.py` and
   `rrt_gazebo/config/bridge.yaml`. Verify the direction and message types
   for velocity, odometry and clock against a running instance.
3. Build the waypoint controller in `rrt_navigation/`, with parameters in
   `config/` and ROS launch descriptions in `launch/`. Verify manual paths,
   loss of odometry, cancellation and final stopping before using planner data.
4. Add coordinate conversion, environment validation and SDF generation in
   `simulation/`. Write per-session worlds under `generated/worlds/`.
   Exercise rotation, polygon extrusion and overlaps with geometry fixtures.
5. Extend the shared C collision checks and CLI configuration with optional
   footprint clearance. Test complete edges and boundaries, retaining the
   point-planning default. Extend the environment representation consistently
   across C, Flask and Canvas for additional shapes.
6. Execute outputs from each planner, measuring goal error, cross-track error,
   trajectory length and elapsed time. Validate the snapshot before launch.
7. Add local session management and export to the backend and controls to the
   existing frontend. Test readiness, invalidation, failures and shutdown.
8. Evaluate Pure Pursuit after waypoint tracking passes. Record reproducible
   build, launch and acceptance procedures in this directory.

Record results at each milestone and proceed automatically when its foundational tests pass. Keep generated sessions, ROS build
products and caches separate from authored resources.

## Milestone 2.2 progress

Created the custom model and empty test world. Model SDF validation passed.
A headless Gazebo 8.11.0 run loaded the world and rover, initialized physics,
and confirmed that DiffDrive subscribes to /cmd_vel. The sandbox initially
prevented standard Gazebo logging and network-interface discovery. The
approved execution outside that sandbox successfully initialized the server.
Physical stability, motion directions, caster behavior, stopping and visual
inspection remain pending. This milestone is incomplete.

### Automated physics results

The independent ground-truth test in
`simulation/tests/test_robot_motion.py` passed all assertions. Forward travel
was 0.3575 m, backward travel 0.3581 m, counterclockwise rotation 0.9916 rad,
clockwise rotation -0.9999 rad, and curved travel 0.2692 m with 0.8666 rad
rotation. Stopping drift stayed below 0.01 m after settling. Ground-reference
height stayed within 0.02 m. Visual inspection remains pending.

## Milestone 2.3 progress

Added the Gazebo ament package, simulation launch description, and explicit
ROS-to-Gazebo velocity and Gazebo-to-ROS odometry/clock bridges. Live ROS
communication validation remains pending.

## Milestone 2.2 completed

Accepted as complete following the robot motion tests and user confirmation.
The authored rover geometry is preserved.

## Milestone 2.3 completed

Real ROS velocity commands passed through ros_gz_bridge and moved the rover.
Odometry returned through the bridge and enabled closed-loop navigation.
Manual-path runs exercise both directions of communication.

## Milestone 2.4 completed

Straight, L-shaped and multiple-turn paths reached their goals. Initial
wheel-odometry-only tracking passed with under 8 mm reported cross-track error.
Independent Gazebo pose monitoring exposed accumulated wheel slip of roughly
1 cm on turns. The controller now uses Gazebo ground truth as simulated
localization correction while requiring fresh ROS wheel odometry. Metrics
are measured against physical pose. Additional tests follow this correction.

## Milestone 2.5 implemented

Structured XML world generation handles circles, rotated rectangles, triangles
and simple concave polygons. Ear clipping decomposes polygons into convex
triangular prisms with identical visual and collision meshes. Overlapping
models remain static and retain original geometry. Coordinate round-trip,
rotation, mesh generation and overlap tests pass. Generated files are stored
under per-session generated/worlds directories.

## Milestone 2.6 completed

Both C planners use shared complete-segment clearance checks. The conservative
robot sweep radius is 0.219544984 m, dominated by the chassis rear corner.
Default safety margin is 0.05 m, minimum 0.03 m. Point planning remains the
default. Tests cover narrow passages, rotated obstacles, concave polygons,
invalid endpoints, boundaries, overlapping geometry and infeasible paths.
The existing C regression suite passes.

## Milestones 2.7 and 2.8 implemented, validation in progress

The actual C planner node-ID path is resolved to ordered waypoints, checked
edge by edge with the C collision engine, exported or launched locally.
Website controls select point or physical planning, safety margin, optional
clearance outlines, launch, stop and export. Editing invalidates the snapshot
and stops an active simulation. Each session owns its process groups and
isolated transport partition. Readiness uses actual feedback.

## Milestones 2.7 and 2.8 validation

Both actual C planners completed physical execution in the generated test
scene containing a circle, rotated rectangle, triangle, concave polygon and
overlapping static models.

| Metric | RRT | RRT* |
|---|---:|---:|
| Planning time | 0.025 ms | 8.276 ms |
| Planned length | 2.71136 m | 2.22237 m |
| Executed length | 2.72176 m | 2.20899 m |
| Navigation elapsed time | 50.039 s | 32.273 s |
| Mean cross-track error | 0.00244 m | 0.00110 m |
| Maximum cross-track error | 0.01154 m | 0.00826 m |
| Final goal error | 0.01457 m | 0.01494 m |
| Obstacle contact occurrences | 0 | 0 |
| Result | Succeeded | Succeeded |

Timing is from this machine's actual runs. Navigation elapsed time includes
initial readiness. Ground-truth localization and contact monitoring were active.
The mesh-normal failure was corrected by generating explicit per-face normals.
Contact subscriptions use the actual scoped topics exposed by Harmonic.

## Milestone 2.9 decision

Waypoint tracking remains the selected controller to prioritize accurate
turns and clearance. Optional Pure Pursuit is deferred. The original planner
path is followed without smoothing or corner shortcuts.

## Milestone 2.10 validation

The C regression tests and 15 Python geometry/API tests pass. Live safety tests
verified odometry-loss stopping and cancellation with process cleanup.
The robot motion test and straight/L/multiple-turn controller tests also passed.
Final browser and graphical checks are recorded below when completed.

## Launcher environment repair — 25 November 2026

A user-exported session failed because the console script could not discover
rrt-navigation Python package metadata in an unsourced workspace environment.
The launcher now loads the built workspace setup into its subprocess
environment before dependency checks and launch. Failure status includes the
exact log location and component exit codes. The backend accepts --port for
running a separate instance when the default port is occupied.

The 15 geometry/API regression tests pass after this repair. The existing
local backend was restarted with simulation enabled. The user's downloaded
snapshot is being verified with inherited Python and workspace paths removed.

The downloaded snapshot completed successfully in headless Gazebo with the
parent PYTHONPATH, AMENT_PREFIX_PATH and COLCON_PREFIX_PATH removed. It reached
waypoint 18 in 172.342 s, travelled 10.2053 m, recorded zero obstacle contacts,
and finished 0.01454 m from the goal. Maximum cross-track error was 0.01036 m.
This repair was verified through physical execution; GUI rendering was not
retested during this repair.
