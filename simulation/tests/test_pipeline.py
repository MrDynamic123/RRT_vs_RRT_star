"""Run real C planning and Gazebo execution through the local session manager."""

import json
import time
from simulation.environment_validator import (
    validate_environment,
    run_planner,
    validate_path,
)
from simulation.simulation_launcher import SimulationManager


def execute(algorithm):
    environment = validate_environment(
        dict(
            algorithm=algorithm,
            width=240,
            height=200,
            start=[40, 40],
            goal=[200, 160],
            step_size=35,
            goal_threshold=40,
            max_iterations=1500,
            seed=7,
            planning_mode="physical",
            obstacles=[
                dict(type="circle", x=120, y=100, radius=18),
                dict(type="rectangle", x=110, y=90, width=25, height=20, rotation=0.3),
                dict(type="triangle", vertices=[[200, 10], [220, 10], [210, 25]]),
                dict(
                    type="polygon",
                    vertices=[
                        [10, 170],
                        [40, 170],
                        [40, 180],
                        [25, 180],
                        [25, 190],
                        [10, 190],
                    ],
                ),
            ],
        )
    )
    result = run_planner(environment)
    assert result["success"], "Planner did not find a path"
    nodes = {n["id"]: n for n in result["nodes"]}
    path = [[nodes[i]["x"], nodes[i]["y"]] for i in result["path_node_ids"]]
    validate_path(environment, path)
    manager = SimulationManager()
    try:
        manager.launch(environment, path, gui=False)
        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            status = manager.status()
            if status["state"] in ("failed", "succeeded"):
                report = dict(
                    algorithm=algorithm,
                    planning_ms=result["runtime_ms"],
                    planned_length_m=result["path_length"] * 0.01,
                    **status
                )
                print(json.dumps(report), flush=True)
                (manager.directory / "metrics.json").write_text(
                    json.dumps(report, indent=2)
                )
                assert status["state"] == "succeeded", manager.directory
                assert status["final_goal_error"] < 0.02
                assert (
                    status["collision_occurrences"] == 0
                ), "Contact feedback missing or collision detected"
                return report
            time.sleep(0.2)
        raise TimeoutError("Pipeline timed out")
    finally:
        manager.stop()


if __name__ == "__main__":
    for algorithm in ("rrt", "rrt_star"):
        execute(algorithm)
