"""Validated HTTP bridge; C owns planning and collision decisions."""
import json
import os
import subprocess
from flask import Flask, jsonify, request, send_from_directory

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANNER = os.path.join(ROOT, "planner")
app = Flask(__name__, static_folder=os.path.join(ROOT, "frontend"), static_url_path="")

def valid(payload):
    required = ("algorithm","width","height","start","goal","step_size","goal_threshold","max_iterations","seed","obstacles")
    if not isinstance(payload,dict) or any(key not in payload for key in required): return "Missing required planning fields."
    if payload["algorithm"] not in ("rrt","rrt_star"): return "Algorithm must be rrt or rrt_star."
    if not (0<payload["width"]<=2000 and 0<payload["height"]<=2000): return "Workspace dimensions must be between 1 and 2000."
    if payload["step_size"]<=0 or payload["goal_threshold"]<0 or not 1<=payload["max_iterations"]<=20000: return "Invalid planner parameters."
    if not all(isinstance(payload[key],list) and len(payload[key])==2 for key in ("start","goal")): return "Start and goal must be [x, y]."
    for obstacle in payload["obstacles"]:
        kind=obstacle.get("type","circle") if isinstance(obstacle,dict) else None
        keys=("x","y","radius") if kind=="circle" else ("x","y","width","height")
        if kind not in ("circle","rectangle") or not all(isinstance(obstacle.get(key),(int,float)) for key in keys): return "Use valid circle or rectangle dimensions."
        if any(obstacle[key]<=0 for key in keys[2:]): return "Obstacle dimensions must be positive."
    return None

@app.get("/")
def index(): return send_from_directory(app.static_folder,"index.html")

@app.post("/api/plan")
def plan():
    payload=request.get_json(silent=True); error=valid(payload)
    if error: return jsonify(error=error),400
    try:
        process=subprocess.run([PLANNER],input=json.dumps(payload,separators=(",",":")),text=True,capture_output=True,timeout=8,check=False)
        if process.returncode: return jsonify(error="Planner rejected the configuration."),400
        return jsonify(json.loads(process.stdout))
    except subprocess.TimeoutExpired: return jsonify(error="Planner timed out."),504
    except (OSError,json.JSONDecodeError): return jsonify(error="Planner returned an invalid response."),500

if __name__=="__main__": app.run(debug=True)
