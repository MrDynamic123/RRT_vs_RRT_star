# RRT and RRT* Path Planning

An educational Canvas application backed by C implementations of RRT and RRT*.
Point planning supports tree replay. Physical-rover planning adds conservative
clearance and can execute the resulting path in local Gazebo Harmonic.

## Phase 1

```bash
make
make test
python3 -m pip install -r requirements.txt
python3 backend/app.py
```

Open http://127.0.0.1:5000. Select an algorithm, place obstacles, drag start and
goal, and run the planner. The default mode plans for a point robot.
Physical rover mode includes the footprint and a configurable safety margin.

## Local Gazebo simulation

```bash
source /opt/ros/jazzy/setup.bash
make
cd ros2_ws
colcon build --symlink-install
cd ..
source ros2_ws/install/setup.bash
RRT_ENABLE_SIMULATION=1 python3 backend/app.py
```

Generate a successful path in Physical rover mode and click Launch Gazebo
Simulation. The custom rover follows that path in a generated world.
ROS and Gazebo are required only for local execution.

Detailed dependency, build, export, test and graphical verification instructions
are in [the simulation guide](docs/SIMULATION_GUIDE.md). Robot geometry and
clearance calculations are in [the robot design notes](docs/ROBOT_DESIGN.md).
Actual milestone results are in [the Phase 2 record](docs/PHASE_2.md).

## Repository

- `algorithms/` contains the C planners, tree, geometry and collision engine.
- `main.c` adapts JSON requests to the C engine.
- `backend/` contains the Flask application.
- `frontend/` contains the Canvas editor and simulation controls.
- `ros2_ws/src/` contains rover description, Gazebo and navigation packages.
- `simulation/` contains validation, world generation and process management.
- `tests/` and `simulation/tests/` contain regression and integration tests.
- `generated/` contains ignored session artifacts.
- `docs/` contains design, testing and operation documentation.

## CLI planning

The planner reads a JSON object on standard input and writes JSON to standard
output. The optional `clearance` field is in logical planning units and defaults
to zero. Rectangle rotation is in radians about the rectangle centre. Polygon
vertices are absolute logical coordinates. Tangency is treated as collision.

```bash
echo '{"algorithm":"rrt","width":800,"height":600,"start":[55,55],"goal":[745,545],"step_size":20,"goal_threshold":25,"max_iterations":3000,"seed":42,"clearance":27,"obstacles":[{"type":"circle","x":400,"y":300,"radius":65}]}' | ./planner
```

The response includes the insertion-ordered tree, ordered path node IDs,
planning events, runtime and path length. Flask derives physical clearance
from the authored SDF and enforces the minimum margin independently of
client-supplied clearance.
