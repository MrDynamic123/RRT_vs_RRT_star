"""HTTP regressions for point planning and simulation validation."""

import os
import unittest
from unittest.mock import patch
from backend.app import app
from simulation.tests.test_geometry import environment


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.client = app.test_client()

    def test_point_planning_and_frontend(self):
        response = self.client.get("/")
        self.assertEqual(response.status_code, 200)
        response.close()
        result = self.client.post("/api/plan", json=environment(planning_mode="point"))
        self.assertEqual(result.status_code, 200)
        self.assertTrue(result.json["success"])
        self.assertEqual(result.json["clearance"], 0)

    def test_malformed_and_nonfinite(self):
        for data in (None, [], {}, {"width": float("nan")}):
            self.assertEqual(self.client.post("/api/plan", json=data).status_code, 400)

    def test_clearance_cannot_be_overridden(self):
        result = self.client.post("/api/plan", json=environment(clearance=0))
        self.assertGreater(result.json["clearance"], 21.9)

    def test_hosted_simulation_disabled(self):
        with patch.dict(os.environ, {"RRT_ENABLE_SIMULATION": "0"}):
            self.assertEqual(
                self.client.post("/api/simulation/launch", json={}).status_code, 400
            )

    def test_cross_origin_and_remote_rejected(self):
        with patch.dict(os.environ, {"RRT_ENABLE_SIMULATION": "1"}):
            self.assertEqual(
                self.client.post(
                    "/api/simulation/launch",
                    json={},
                    headers={"Origin": "https://example.com"},
                ).status_code,
                400,
            )
            self.assertEqual(
                self.client.post(
                    "/api/simulation/launch",
                    json={},
                    environ_overrides={"REMOTE_ADDR": "192.0.2.1"},
                ).status_code,
                400,
            )

    def test_export_and_invalid_path(self):
        result = self.client.post("/api/plan", json=environment()).json
        nodes = {n["id"]: n for n in result["nodes"]}
        path = [[nodes[i]["x"], nodes[i]["y"]] for i in result["path_node_ids"]]
        data = dict(environment=result["environment"], path=path)
        self.assertEqual(
            self.client.post("/api/simulation/export", json=data).status_code, 200
        )
        data["path"][0] = [0, 0]
        self.assertEqual(
            self.client.post("/api/simulation/export", json=data).status_code, 400
        )


if __name__ == "__main__":
    unittest.main()
