# Local simulation guide

## Build and start

Run these commands from the repository root on Ubuntu 24.04 with ROS 2 Jazzy,
Gazebo Harmonic and ros_gz_bridge installed.

```bash
source /opt/ros/jazzy/setup.bash
make
make test
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
cd ros2_ws
colcon build --symlink-install
cd ..
source ros2_ws/install/setup.bash
RRT_ENABLE_SIMULATION=1 python3 backend/app.py
```

Open http://127.0.0.1:5000. Select Physical rover, choose a safety margin,
design the environment and run either planner. Click Launch Gazebo Simulation
after planning succeeds. Stop simulation ends that session's processes.

Start and goal can be dragged. Circle, rectangle, triangle and concave-polygon
tools place obstacles. New rectangles use the specified rotation in degrees.
The environment representation and export support arbitrary simple polygons
with 3–64 vertices. Polygon vertices are absolute logical planning coordinates.
Rectangles use top-left coordinates and radians clockwise about their centres.
Overlapping obstacles remain separate static models.

The minimum margin is 0.03 m, the default is 0.05 m. The robot radius is derived
from its SDF and cannot be reduced from the browser. Show clearance boundaries
displays the obstacle expansion used by physical planning. Editing the map,
planning mode or planning parameters invalidates the snapshot and stops an
active session.

Phase 1 runs independently with `python3 backend/app.py`. ROS processes launch
only when local simulation is enabled. Hosted applications can plan and export
physical paths. Export environment and path downloads a JSON snapshot.

## Exported simulation

From a sourced local shell at the repository root, run

```bash
python3 -m simulation.simulation_launcher /path/to/rrt-simulation.json
```

For a server-only simulation, add `--headless`. The path is validated again
before launch. The controller follows the exported C planner waypoints.

The standalone empty-world demonstration is available after building

```bash
ros2 launch rrt_gazebo simulation.launch.py
```

That launch starts the rover and bridge. The integrated website or CLI workflow
also starts the navigation controller with its validated session.

## Session data and safety

Worlds and polygon meshes are stored in `generated/worlds/<session>/`.
Snapshots, status and process logs are stored in `generated/sessions/<session>/`.
The generated directory is ignored by Git.

Each session uses its own Gazebo transport partition and ROS domain. Read
the session manager code if attaching separate ROS inspection tools, since
their environment must match the session. Controller topics include
/cmd_vel, /odom, /planned_path, /executed_path and /navigation_status.
The bridge supplies /clock. Planned and executed paths use the world frame.

The controller waits for real odometry and physical-pose feedback. It rotates
in place for sharp turns, tracks each original waypoint, and limits speed
according to the configured margin and the rover's acceleration limit.
Gazebo ground truth provides simulated localization correction to wheel
odometry. This is a simulation controller and requires an alternative
localization source for hardware.

Navigation stops on stale feedback, excessive tracking error, obstacle contact,
time reset, stalled progress, timeout or cancellation. The supervisor stops
the owned processes if a component fails. Closing the browser does not cancel
a running navigation session. Use Stop simulation or terminate the local
backend to stop it.

## Automated validation

```bash
make test
python3 -m unittest simulation.tests.test_geometry simulation.tests.test_api -v
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 simulation/tests/test_robot_motion.py
python3 simulation/tests/test_navigation.py
python3 -m simulation.tests.test_pipeline
python3 -m simulation.tests.test_safety
```

The pipeline test plans with both C algorithms and runs real Gazebo physics,
the ROS bridge and the controller. Its scene includes overlapping obstacles,
a rotated rectangle, a circle, a triangle and a concave polygon.

## Consolidated graphical verification

1. Launch from the website in Physical rover mode.
2. Confirm the navy chassis, two driven wheels and passive caster are visible.
3. Compare obstacle positions, dimensions and rotation with the browser.
4. Verify the robot visibly rotates before sharp turns and stops at the goal.
5. Inspect Simulation status and the session status.json for success or failure.
6. Edit the map during a second run and verify that the session stops.
7. Repeat with RRT* and with overlapping obstacles.

A desktop display and working Gazebo rendering are required for GUI inspection.
Headless physics tests establish navigation behavior independently of rendering.

## Existing server and workspace setup

If port 5000 is occupied by this project's backend, use the existing website
at http://127.0.0.1:5000. To run a separate instance, choose another port

```bash
RRT_ENABLE_SIMULATION=1 python3 backend/app.py --port 5002
```

Open http://127.0.0.1:5002 for that instance. Restart an existing backend after
updating its source so it loads the new launcher code.

The simulation launcher now loads ros2_ws/install/setup.bash into its child
process environment automatically. This includes the Python package metadata
needed by the waypoint_follower console script. Build the workspace first.
Failure reports include the exact session log path and process exit codes.
