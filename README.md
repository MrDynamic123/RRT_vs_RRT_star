# RRT & RRT* Path Planning — Phase 1

An educational 2D point-robot planner. The algorithms, geometry, collision checks, tree storage, and RRT* rewiring are written from scratch in C. Flask only validates requests and starts the C process; Canvas only renders results.

## Run

```bash
make
make test
python3 -m pip install flask
python3 backend/app.py
```

Open `http://127.0.0.1:5000`. Choose RRT or RRT*, set parameters, drag start/goal, add circular obstacles, and run. The seed makes C runs reproducible on the same build/platform.

## CLI contract

`./planner` reads one JSON object from standard input and writes one JSON result to standard output. Example:

```bash
echo '{"algorithm":"rrt","width":800,"height":600,"start":[50,50],"goal":[750,550],"step_size":15,"goal_threshold":20,"max_iterations":3000,"seed":42,"obstacles":[{"x":400,"y":300,"radius":65}]}' | ./planner
```

The response includes the complete insertion-ordered tree and, on success, a start-to-exact-goal path. Tangency with an obstacle is treated as collision.

## Structure

- `algorithms/`: C node/tree ownership, geometry, collision, RRT, and RRT*.
- `main.c`: strict lightweight JSON CLI adapter and JSON result serializer.
- `backend/app.py`: validated synchronous `POST /api/plan` bridge.
- `frontend/`: accessible, responsive Canvas workspace and results inspector.
- `tests/`: core C integration tests.

## Phase 1 limitations

This baseline supports circular obstacles, linear nearest/near-neighbor scans, and complete-result replay. Rectangle/polygon editing, event-by-event replay, undo/redo, and Gazebo/ROS integration are intentionally not included. Gazebo/ROS is Phase 2 and has not been implemented.
