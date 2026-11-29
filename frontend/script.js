const canvas = document.querySelector('#canvas');
const context = canvas.getContext('2d');

const HIGHLIGHT_DURATION_MS = 400;

const SPEEDS = {
  slow: 0.5,
  normal: 1,
  fast: 2,
  instant: 99
};

const controls = {
  play: document.querySelector('#play'),
  step: document.querySelector('#step-forward'),
  restart: document.querySelector('#restart'),
  mode: document.querySelector('#mode'),
  speed: document.querySelector('#speed'),
  run: document.querySelector('#run'),
  clear: document.querySelector('#clear'),
  message: document.querySelector('#message')
};

const state = {
  algorithm: 'rrt',
  tool: 'select',
  start: {
    x: 55,
    y: 55
  },
  goal: {
    x: 745,
    y: 545
  },
  obstacles: [
    {
      type: 'circle',
      x: 400,
      y: 300,
      radius: 70
    }
  ],
  result: null,
  visible: [],
  eventIndex: 0,
  playing: false,
  lastFrame: 0,
  drag: null,
  highlight: null
};

function pointerPosition(event) {
  const bounds = canvas.getBoundingClientRect();

  return {
    x: (event.clientX - bounds.left) * canvas.width / bounds.width,
    y: (event.clientY - bounds.top) * canvas.height / bounds.height
  };
}

function drawMarker(point, color) {
  context.fillStyle = color;
  context.beginPath();
  context.arc(point.x, point.y, 9, 0, Math.PI * 2);
  context.fill();
}

function drawGrid() {
  context.strokeStyle = '#e9e5dc';
  context.lineWidth = 1;

  for (let x = 0; x <= canvas.width; x += 40) {
    context.beginPath();
    context.moveTo(x, 0);
    context.lineTo(x, canvas.height);
    context.stroke();
  }

  for (let y = 0; y <= canvas.height; y += 40) {
    context.beginPath();
    context.moveTo(0, y);
    context.lineTo(canvas.width, y);
    context.stroke();
  }
}

function obstacleOutline(obstacle) {
  context.beginPath();
  if (obstacle.type === 'rectangle') {
    context.rect(-obstacle.width / 2, -obstacle.height / 2, obstacle.width, obstacle.height);
  } else if (obstacle.vertices) {
    obstacle.vertices.forEach(([x, y], index) => {
      if (index === 0) context.moveTo(x, y);
      else context.lineTo(x, y);
    });
    context.closePath();
  } else {
    context.arc(obstacle.x, obstacle.y, obstacle.radius, 0, Math.PI * 2);
  }
}

function drawObstacles() {
  for (const obstacle of state.obstacles) {
    context.save();
    if (obstacle.type === 'rectangle') {
      context.translate(obstacle.x + obstacle.width / 2, obstacle.y + obstacle.height / 2);
      context.rotate(obstacle.rotation || 0);
    }
    obstacleOutline(obstacle);
    if (document.querySelector('#show-clearance').checked && state.result?.clearance > 0) {
      context.strokeStyle = 'rgba(166,107,91,0.22)';
      context.lineWidth = state.result.clearance * 2;
      context.lineJoin = 'round';
      context.stroke();
    }
    context.fillStyle = '#63758A';
    context.fill();
    context.restore();
  }
}

function drawTree(nodesById) {
  for (const node of state.visible) {
    const parent = nodesById.get(node.parent_id);

    if (!parent) {
      continue;
    }

    const isHighlighted = state.highlight &&
      state.highlight.nodeId === node.id &&
      state.highlight.parentId === parent.id;

    context.strokeStyle = isHighlighted ? '#C59B38' : '#63758A';
    context.lineWidth = isHighlighted ? 3 : 1;
    context.beginPath();
    context.moveTo(parent.x, parent.y);
    context.lineTo(node.x, node.y);
    context.stroke();
  }

  for (const node of state.visible) {
    const isHighlighted = state.highlight &&
      state.highlight.nodeId === node.id;

    context.fillStyle = isHighlighted ? '#C59B38' : '#63758A';
    context.beginPath();
    context.arc(node.x, node.y, isHighlighted ? 5 : 3, 0, Math.PI * 2);
    context.fill();
  }
}

function drawPath() {
  if (!state.result || !state.result.success) {
    return;
  }

  if (state.eventIndex < state.result.events.length) {
    return;
  }

  const allNodesById = new Map(
    state.result.nodes.map((node) => [node.id, node])
  );

  context.strokeStyle = '#547267';
  context.lineWidth = 4;
  context.beginPath();

  state.result.path_node_ids.forEach((nodeId, index) => {
    const node = allNodesById.get(nodeId);

    if (index === 0) {
      context.moveTo(node.x, node.y);
    } else {
      context.lineTo(node.x, node.y);
    }
  });

  context.stroke();
}

function draw(now = performance.now()) {
  if (state.highlight && now >= state.highlight.expiresAt) {
    state.highlight = null;
  }

  context.clearRect(0, 0, canvas.width, canvas.height);

  drawGrid();
  drawObstacles();
  if (document.querySelector('#show-clearance').checked && state.result?.clearance > 0) {
    const clearance = state.result.clearance;
    context.save();
    context.strokeStyle = '#A66B5B';
    context.setLineDash([5, 5]);
    context.lineWidth = 1;
    context.strokeRect(clearance, clearance, canvas.width - 2 * clearance, canvas.height - 2 * clearance);
    context.restore();
  }

  const visibleNodesById = new Map(
    state.visible.map((node) => [node.id, node])
  );

  drawTree(visibleNodesById);
  drawPath();

  context.lineWidth = 1;
  drawMarker(state.start, '#547267');
  drawMarker(state.goal, '#A66B5B');
}

function invalidate() {
  invalidateSimulation();
  state.playing = false;
  state.result = null;
  state.visible = [];
  state.eventIndex = 0;
  state.highlight = null;

  controls.message.textContent = 'Environment changed; run again.';
  draw();
}

function applyEvent(event, now) {
  if (event.type === 'NODE_INSERTED' || event.type === 'GOAL_CONNECTED') {
    const node = state.result.nodes.find((item) => item.id === event.node_id);
    const isAlreadyVisible = state.visible.some((item) => item.id === event.node_id);

    if (node && !isAlreadyVisible) {
      state.visible.push({ ...node });
    }

    state.highlight = {
      nodeId: event.node_id,
      parentId: event.parent_id,
      expiresAt: now + HIGHLIGHT_DURATION_MS
    };
  }

  if (event.type === 'NODE_REWIRED') {
    const node = state.visible.find((item) => item.id === event.node_id);

    if (node) {
      node.parent_id = event.parent_id;
    }
  }
}

function speedMultiplier() {
  const speedName = controls.speed.value;

  return SPEEDS[speedName] ?? SPEEDS.normal;
}

function batchSize() {
  if (controls.mode.value === 'instant') {
    return Infinity;
  }

  if (controls.mode.value === 'fast') {
    return 50;
  }

  if (controls.mode.value === 'step') {
    return 0;
  }

  if (state.visible.length < 50) {
    return 1;
  }

  if (state.visible.length < 250) {
    return 5;
  }

  if (state.visible.length < 1000) {
    return 20;
  }

  return 50;
}

function animationFrame(now) {
  if (!state.playing || !state.result) {
    return;
  }

  const eventBatchSize = batchSize();
  const stepDelay = HIGHLIGHT_DURATION_MS / speedMultiplier();
  const isNextDetailedStepDue = now - state.lastFrame >= stepDelay;

  if (eventBatchSize === Infinity) {
    while (state.eventIndex < state.result.events.length) {
      applyEvent(state.result.events[state.eventIndex], now);
      state.eventIndex += 1;
    }
  } else if (eventBatchSize > 1) {
    for (
      let batchIndex = 0;
      batchIndex < eventBatchSize && state.eventIndex < state.result.events.length;
      batchIndex += 1
    ) {
      applyEvent(state.result.events[state.eventIndex], now);
      state.eventIndex += 1;
    }
  } else if (isNextDetailedStepDue &&
             state.eventIndex < state.result.events.length) {
    applyEvent(state.result.events[state.eventIndex], now);
    state.eventIndex += 1;
    state.lastFrame = now;
  }

  draw(now);

  const hasEventsRemaining = state.eventIndex < state.result.events.length;
  const hasActiveHighlight = state.highlight !== null;

  if (hasEventsRemaining || hasActiveHighlight) {
    requestAnimationFrame(animationFrame);
  } else {
    state.playing = false;
  }
}

function addObstacleAt(point) {
  if (state.tool === 'triangle' || state.tool === 'polygon') {
    const offsets = state.tool === 'triangle'
      ? [[0, -40], [45, 40], [-45, 40]]
      : [[-40, -40], [40, -40], [40, 0], [0, 0], [0, 40], [-40, 40]];
    state.obstacles.push({
      type: state.tool,
      vertices: offsets.map(([x, y]) => {
        const angle = Number(document.querySelector('#obstacle-rotation').value) * Math.PI / 180;
        return [point.x + x * Math.cos(angle) - y * Math.sin(angle),
                point.y + x * Math.sin(angle) + y * Math.cos(angle)];
      })
    });
    invalidate();
    return;
  }
  if (state.tool === 'circle') {
    state.obstacles.push({
      type: 'circle',
      x: point.x,
      y: point.y,
      radius: 40
    });
    invalidate();
    return;
  }

  if (state.tool === 'rectangle') {
    state.obstacles.push({
      type: 'rectangle',
      x: point.x,
      y: point.y,
      width: 80,
      height: 55,
      rotation: Number(document.querySelector('#obstacle-rotation').value) * Math.PI / 180
    });
    invalidate();
  }
}

canvas.addEventListener('pointerdown', (event) => {
  const point = pointerPosition(event);

  if (Math.hypot(point.x - state.start.x, point.y - state.start.y) < 16) {
    state.drag = 'start';
    return;
  }

  if (Math.hypot(point.x - state.goal.x, point.y - state.goal.y) < 16) {
    state.drag = 'goal';
    return;
  }

  addObstacleAt(point);
});

canvas.addEventListener('pointermove', (event) => {
  if (!state.drag) {
    return;
  }

  Object.assign(state[state.drag], pointerPosition(event));
  invalidate();
});

canvas.addEventListener('pointerup', () => {
  state.drag = null;
});

document.querySelectorAll('[data-algorithm]').forEach((button) => {
  button.onclick = () => {
    state.algorithm = button.dataset.algorithm;

    document.querySelectorAll('[data-algorithm]').forEach((item) => {
      item.classList.toggle('active', item === button);
    });

    invalidate();
  };
});

document.querySelectorAll('[data-tool]').forEach((button) => {
  button.onclick = () => {
    state.tool = button.dataset.tool;

    document.querySelectorAll('[data-tool]').forEach((item) => {
      item.classList.toggle('active', item === button);
    });
  };
});

controls.clear.onclick = () => {
  state.obstacles = [];
  invalidate();
};

controls.play.onclick = () => {
  if (!state.result) {
    return;
  }

  state.playing = !state.playing;

  if (state.playing) {
    state.lastFrame = performance.now();
    requestAnimationFrame(animationFrame);
  }
};

controls.restart.onclick = () => {
  if (!state.result) {
    return;
  }

  state.visible = state.result.nodes.length ? [state.result.nodes[0]] : [];
  state.eventIndex = 0;
  state.highlight = null;
  draw();
};

controls.step.onclick = () => {
  if (!state.result || state.eventIndex >= state.result.events.length) {
    return;
  }

  applyEvent(state.result.events[state.eventIndex], performance.now());
  state.eventIndex += 1;
  draw();
};

function plannerPayload() {
  return {
    algorithm: state.algorithm,
    planning_mode: document.querySelector('#planning-mode').value,
    safety_margin: Number(document.querySelector('#safety-margin').value),
    width: 800,
    height: 600,
    start: [state.start.x, state.start.y],
    goal: [state.goal.x, state.goal.y],
    step_size: Number(document.querySelector('#step').value),
    goal_threshold: Number(document.querySelector('#threshold').value),
    max_iterations: Number(document.querySelector('#iterations').value),
    seed: Number(document.querySelector('#seed').value),
    obstacles: state.obstacles
  };
}

function displayMetrics(result) {
  document.querySelector('#status').textContent = result.success ? 'Success' : 'No path';
  document.querySelector('#runtime').textContent = `${result.runtime_ms} ms`;
  document.querySelector('#result-iterations').textContent = result.iterations;
  document.querySelector('#nodes').textContent = result.node_count;
  document.querySelector('#cost').textContent = result.path_length ?? '—';
}

controls.run.onclick = async () => {
  invalidate();
  const revision = environmentRevision;
  try {
    const response = await fetch('/api/plan', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json'
      },
      body: JSON.stringify(plannerPayload())
    });
    const result = await response.json();

    if (!response.ok) {
      throw Error(result.error);
    }

    if (revision !== environmentRevision) return;
    state.result = result;
    state.visible = result.nodes.length ? [result.nodes[0]] : [];
    state.eventIndex = 0;
    state.highlight = null;

    updateSimulationControls();
    displayMetrics(result);
    controls.message.textContent = 'C event log ready. Press Play.';
    draw();
  } catch (error) {
    controls.message.textContent = error.message;
  }
};



let environmentRevision = 0;
let simulationActive = false;
let simulationEnabled = false;
const launchButton = document.querySelector('#launch-simulation');
const stopButton = document.querySelector('#stop-simulation');
const exportButton = document.querySelector('#export-simulation');
const simulationStatus = document.querySelector('#simulation-status');

function updateSimulationControls() {
  const valid = state.result?.success && state.result.environment?.planning_mode === 'physical';
  launchButton.disabled = !valid || !simulationEnabled || simulationActive;
  exportButton.disabled = !valid;
  stopButton.disabled = !simulationActive;
}

async function simulationRequest(endpoint, payload) {
  const response = await fetch('/api/simulation/' + endpoint, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(payload || {})
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.error);
  return data;
}

function simulationSnapshot() {
  const nodes = new Map(state.result.nodes.map(node => [node.id, node]));
  return {
    environment: state.result.environment,
    path: state.result.path_node_ids.map(id => [nodes.get(id).x, nodes.get(id).y])
  };
}

function invalidateSimulation() {
  environmentRevision += 1;
  launchButton.disabled = true;
  exportButton.disabled = true;
  if (simulationActive) stopSimulation();
}

async function stopSimulation() {
  try {
    const data = await simulationRequest('stop');
    simulationStatus.textContent = data.message;
    simulationActive = false;
    updateSimulationControls();
  } catch (error) {
    simulationStatus.textContent = error.message;
  }
}

launchButton.onclick = async () => {
  simulationActive = true;
  updateSimulationControls();
  try {
    const data = await simulationRequest('launch', simulationSnapshot());
    simulationStatus.textContent = data.message;
  } catch (error) {
    simulationActive = false;
    simulationStatus.textContent = error.message;
    updateSimulationControls();
  }
};
stopButton.onclick = stopSimulation;
exportButton.onclick = async () => {
  try {
    const data = await simulationRequest('export', simulationSnapshot());
    const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
    const link = document.createElement('a');
    link.href = url;
    link.download = 'rrt-simulation.json';
    link.click();
    URL.revokeObjectURL(url);
  } catch (error) {
    simulationStatus.textContent = error.message;
  }
};
for (const id of ['planning-mode', 'safety-margin', 'step', 'threshold', 'iterations', 'seed']) {
  document.querySelector('#' + id).addEventListener('change', invalidate);
}
document.querySelector('#show-clearance').onchange = () => draw();
setInterval(async () => {
  if (!simulationActive) return;
  try {
    const response = await fetch('/api/simulation/status');
    const data = await response.json();
    simulationStatus.textContent = data.message || data.error;
    if (['failed', 'stopped', 'cancelled'].includes(data.state)) {
      simulationActive = false;
      updateSimulationControls();
    }
  } catch (error) {
    simulationStatus.textContent = 'Simulation status unavailable. Use Stop to retry shutdown.';
  }
}, 1000);
fetch('/api/simulation/config').then(response => response.json()).then(config => {
  simulationEnabled = config.enabled;
  document.querySelector('#robot-size').textContent =
    'Rover radius ' + config.robot_radius.toFixed(3) + ' m plus safety margin.';
  if (!simulationEnabled) simulationStatus.textContent = 'Export a physical path to run on your local ROS installation.';
  updateSimulationControls();
}).catch(error => { simulationStatus.textContent = error.message; });
draw();
