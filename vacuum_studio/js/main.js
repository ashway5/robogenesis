/**
 * AeroClean Studio — Main 3D Viewport, Raycast Map Tools & Hardware Loop.
 * Optimized for Windows 11 + Intel integrated graphics.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GRID_SIZE, HALF_WORLD, TRUTH_TYPE, VACUUM_STATE, setGridSize, worldToGrid } from './config.js';
import { VacuumAutonomousAI, computeTrueOptimalPath } from './coveragePlanner.js';
import { FloorplanWorld } from './floorplanWorld.js';
import { HardwareBridge } from './hardwareBridge.js';
import { runMazeBenchmark } from './mazeBenchmark.js';
import { exportMazeJson, exportMazeText, parseImageMaze, parseJsonMaze, parseTextMaze } from './mazeIO.js';
import { initMazeEditor } from './mazeEditor.js';
import { exportGazeboWorld, exportWebotsWorld } from './simExport.js';
import { SlamGrid } from './slamGrid.js';
import { SlamOverlay } from './slamOverlay.js';
import { StudioUI } from './studioUI.js';
import { createVacuumModel } from './vacuumModel.js';

const canvas = document.getElementById('studio-canvas');
const renderer = new THREE.WebGLRenderer({
  canvas,
  antialias: true,
  powerPreference: 'high-performance',
});
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
renderer.shadowMap.enabled = false;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x090d12);

const camera = new THREE.PerspectiveCamera(46, 1, 0.2, 120);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.47;
controls.minDistance = 5;
controls.maxDistance = 72;

const ambient = new THREE.AmbientLight(0x9fb3c8, 0.78);
const hemi = new THREE.HemisphereLight(0xcbd5e1, 0x0f172a, 0.52);
const dir = new THREE.DirectionalLight(0xffffff, 0.85);
dir.position.set(12, 22, 10);
scene.add(ambient, hemi, dir);

// Core Systems
const world = new FloorplanWorld(scene);
world.build('maze_braided');

const vacuumModel = createVacuumModel();
scene.add(vacuumModel.root);

const vacuumModel2 = createVacuumModel();
vacuumModel2.root.visible = false;
scene.add(vacuumModel2.root);

const slam = new SlamGrid();
const overlay = new SlamOverlay(scene);
const hal = new HardwareBridge();
const sharedClaims = new Set();

function handleSolved(winner, label) {
  const opt = computeTrueOptimalPath(world);
  overlay.setOptimalPath(opt);
  if (winner !== ai && ai.state === VACUUM_STATE.SOLVING) ai.state = VACUUM_STATE.SOLVED;
  if (winner !== ai2 && ai2.state === VACUUM_STATE.SOLVING) ai2.state = VACUUM_STATE.SOLVED;
  ai.log('SUCCESS', `${label} reached the Goal! Optimal shortest path = ${opt.length - 1} cells.`);
}

const ai = new VacuumAutonomousAI(world, slam, vacuumModel, hal, {
  sharedClaims,
  onSolved: (w) => handleSolved(w, 'Robot 1'),
});
const ai2 = new VacuumAutonomousAI(world, slam, vacuumModel2, { publishFrame() {} }, {
  sharedClaims,
  skipSlamReset: true,
  onSolved: (w) => handleSolved(w, 'Robot 2'),
});
const ui = new StudioUI();
let coopEnabled = false;

let simRunning = false;
let simSpeed = 1.0;
let activeTool = null; // null | 'NOGO' | 'SPOT'
let camTween = null;

function setCameraView(mode) {
  document.getElementById('btn-view-3d').classList.toggle('active', mode === '3d');
  document.getElementById('btn-view-2d').classList.toggle('active', mode === '2d');
  const scale = GRID_SIZE / 28;
  if (mode === '2d') {
    camTween = { pos: new THREE.Vector3(0, 26 * scale, 0.01), target: new THREE.Vector3(0, 0, 0) };
  } else {
    camTween = { pos: new THREE.Vector3(-11.5 * scale, 14.5 * scale, 13.5 * scale), target: new THREE.Vector3(0, 0, 0) };
  }
}

camera.position.set(-11.5, 14.5, 13.5);
controls.target.set(0, 0, 0);
controls.update();

// Primary Controls
const btnPrimary = document.getElementById('btn-primary-run');
function idleButtonLabel() {
  const mode = document.getElementById('sel-mode').value;
  return mode === 'MAZE_SOLVE' ? 'Solve Maze' : mode === 'EXPLORE_ONLY' ? 'Explore SLAM' : 'Start Auto-Clean';
}

btnPrimary.addEventListener('click', () => {
  if (!simRunning) {
    const mode = document.getElementById('sel-mode').value;
    if (
      ai.state === VACUUM_STATE.IDLE ||
      ai.state === VACUUM_STATE.COMPLETE ||
      ai.state === VACUUM_STATE.SOLVED ||
      ai.state === VACUUM_STATE.CHARGING
    ) {
      ai.startMission(mode);
      if (coopEnabled) ai2.startMission(mode);
    }
    simRunning = true;
    btnPrimary.textContent = 'Pause';
  } else {
    simRunning = false;
    btnPrimary.textContent = 'Resume';
  }
});

document.getElementById('sel-mode').addEventListener('change', () => {
  if (!simRunning) btnPrimary.textContent = idleButtonLabel();
});

document.getElementById('sel-algo').addEventListener('change', (e) => {
  ai.solverAlgo = e.target.value;
  ai2.solverAlgo = e.target.value;
  ai.path = [];
  ai2.path = [];
  ai.log('INFO', `Solver algorithm switched to ${e.target.value}.`);
});

function rebuildCurrentWorld() {
  simRunning = false;
  sharedClaims.clear();
  overlay.setOptimalPath([]);
  btnPrimary.textContent = idleButtonLabel();
  const preset = document.getElementById('sel-preset').value;
  const seed = Number(document.getElementById('input-seed').value) || 42;
  const braidPct = Number(document.getElementById('slider-braid').value) / 100;
  world.build(preset, { seed, braidPct });
  ai.reset(false);
  if (coopEnabled) ai2.reset(true);
}

document.getElementById('sel-size').addEventListener('change', (e) => {
  setGridSize(Number(e.target.value));
  rebuildCurrentWorld();
  setCameraView(document.getElementById('btn-view-2d').classList.contains('active') ? '2d' : '3d');
});

document.getElementById('input-seed').addEventListener('change', rebuildCurrentWorld);
document.getElementById('btn-rand-seed').addEventListener('click', () => {
  document.getElementById('input-seed').value = String(Math.floor(Math.random() * 9999) + 1);
  rebuildCurrentWorld();
});

document.getElementById('slider-braid').addEventListener('input', (e) => {
  document.getElementById('val-braid').textContent = `${e.target.value}%`;
});
document.getElementById('slider-braid').addEventListener('change', rebuildCurrentWorld);

document.getElementById('chk-coop').addEventListener('change', (e) => {
  coopEnabled = e.target.checked;
  vacuumModel2.root.visible = coopEnabled;
  if (coopEnabled) {
    ai2.reset(true);
    if (simRunning) ai2.startMission(document.getElementById('sel-mode').value);
    ai.log('INFO', '2-Robot Cooperative SLAM enabled.');
  }
});

document.getElementById('chk-noise').addEventListener('change', (e) => {
  ai.noiseEnabled = e.target.checked;
  ai2.noiseEnabled = e.target.checked;
  ai.log('INFO', `Realistic LiDAR noise & carpet slip ${e.target.checked ? 'ENABLED' : 'DISABLED'}.`);
});

const benchDialog = document.getElementById('bench-dialog');
document.getElementById('btn-bench-close').addEventListener('click', () => benchDialog.close());
document.getElementById('btn-benchmark').addEventListener('click', async () => {
  const btn = document.getElementById('btn-benchmark');
  btn.disabled = true;
  btn.textContent = 'Running Benchmark...';
  try {
    const report = await runMazeBenchmark(world);
    overlay.setOptimalPath(report.optimalPath);
    document.getElementById('bench-summary').textContent =
      `Grid: ${report.gridSize}x${report.gridSize} | True Optimal Shortest Path: ${report.optimalM.toFixed(2)} m (${Math.max(0, report.optimalPath.length - 1)} steps)`;
    const tbody = document.getElementById('bench-tbody');
    tbody.innerHTML = '';
    for (const r of report.results) {
      const tr = document.createElement('tr');
      tr.style.borderBottom = '1px solid #1e2736';
      tr.innerHTML = `
        <td style="padding:6px; font-weight:600;">${r.label}</td>
        <td style="padding:6px; color:${r.solved ? '#22c55e' : '#ef4444'};">${r.solved ? 'SOLVED' : 'TIMEOUT'}</td>
        <td style="padding:6px;">${r.timeSec.toFixed(1)}s</td>
        <td style="padding:6px;">${r.distanceM.toFixed(1)} m</td>
        <td style="padding:6px;">${r.ratio ? `${r.ratio.toFixed(2)}x` : 'N/A'}</td>
        <td style="padding:6px;">${r.exploredPct.toFixed(1)}%</td>
        <td style="padding:6px;">${r.replans}</td>
      `;
      tbody.appendChild(tr);
    }
    benchDialog.showModal();
    ai.log('SUCCESS', 'Completed 3-algorithm headless benchmark.');
  } finally {
    btn.disabled = false;
    btn.textContent = 'Run 3-Algo Benchmark';
  }
});

initMazeEditor(world, (grid, start, goal) => {
  simRunning = false;
  document.getElementById('sel-preset').value = 'maze_custom';
  document.getElementById('sel-mode').value = 'MAZE_SOLVE';
  btnPrimary.textContent = idleButtonLabel();
  world.loadCustomMaze(grid, start, goal);
  ai.reset();
  ai.log('SUCCESS', 'Applied custom 2D maze design to 3D world.');
});

document.getElementById('btn-dock').addEventListener('click', () => {
  simRunning = true;
  btnPrimary.textContent = 'Pause';
  ai.returnToDock();
  hal.sendRawCommand('dock');
});

document.getElementById('btn-reset').addEventListener('click', rebuildCurrentWorld);
document.getElementById('sel-preset').addEventListener('change', rebuildCurrentWorld);

document.getElementById('slider-speed').addEventListener('input', (e) => {
  simSpeed = parseFloat(e.target.value);
  document.getElementById('val-speed').textContent = `${simSpeed.toFixed(2).replace(/\.00$/, '.0')}x`;
});

// Interactive Maze & Map Tools
const TOOL_BTNS = {
  WALL: 'btn-tool-wall',
  ERASE: 'btn-tool-erase',
  START: 'btn-tool-start',
  GOAL: 'btn-tool-goal',
  CARPET: 'btn-tool-carpet',
  NOGO: 'btn-tool-nogo',
  SPOT: 'btn-tool-spot',
};

function toggleTool(tool) {
  activeTool = activeTool === tool ? null : tool;
  for (const [k, id] of Object.entries(TOOL_BTNS)) {
    document.getElementById(id).classList.toggle('active', activeTool === k);
  }
  document.getElementById('tool-hint').hidden = activeTool === null;
  controls.enabled = activeTool === null || activeTool === 'SPOT';
}

for (const [k, id] of Object.entries(TOOL_BTNS)) {
  document.getElementById(id).addEventListener('click', () => toggleTool(k));
}

// Maze Import / Export
const fileUploadInput = document.getElementById('file-maze-upload');
document.getElementById('btn-upload-maze').addEventListener('click', () => fileUploadInput.click());
fileUploadInput.addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  try {
    let parsed;
    const name = file.name.toLowerCase();
    if (name.endsWith('.json')) {
      parsed = parseJsonMaze(await file.text());
    } else if (name.endsWith('.txt')) {
      parsed = parseTextMaze(await file.text());
    } else {
      parsed = await parseImageMaze(file);
    }
    simRunning = false;
    document.getElementById('sel-preset').value = 'maze_custom';
    document.getElementById('sel-mode').value = 'MAZE_SOLVE';
    btnPrimary.textContent = idleButtonLabel();
    world.loadCustomMaze(parsed.grid, parsed.start, parsed.goal);
    ai.reset();
    ai.log('SUCCESS', `Loaded custom maze "${file.name}" (${GRID_SIZE}x${GRID_SIZE}).`);
  } catch (err) {
    ai.log('FAULT', `Failed to load maze: ${err.message}`);
  } finally {
    fileUploadInput.value = '';
  }
});

function downloadTextFile(filename, content, mime = 'text/plain') {
  const blob = new Blob([content], { type: mime });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  a.click();
  URL.revokeObjectURL(a.href);
}

document.getElementById('btn-save-maze-txt').addEventListener('click', () => {
  downloadTextFile(`maze_${world.presetName}.txt`, exportMazeText(world));
  ai.log('INFO', 'Exported maze as ASCII .txt.');
});

document.getElementById('btn-save-maze-json').addEventListener('click', () => {
  downloadTextFile(`maze_${world.presetName}.json`, exportMazeJson(world), 'application/json');
  ai.log('INFO', 'Exported maze as .json.');
});

document.getElementById('btn-add-dyn').addEventListener('click', () => {
  const obs = world.spawnDynamicObstacle();
  if (obs) ai.log('WARN', `Added moving obstacle ${obs.id} at (${obs.r}, ${obs.c}).`);
});

document.getElementById('btn-fault').addEventListener('click', () => {
  simRunning = true;
  btnPrimary.textContent = 'Pause';
  ai.triggerSensorFault();
});

// Layers
const syncLayers = () => {
  overlay.setVisible(
    document.getElementById('chk-slam').checked,
    document.getElementById('chk-route').checked
  );
};
document.getElementById('chk-slam').addEventListener('change', syncLayers);
document.getElementById('chk-route').addEventListener('change', syncLayers);

// Camera Presets & Docs
document.getElementById('btn-view-3d').addEventListener('click', () => setCameraView('3d'));
document.getElementById('btn-view-2d').addEventListener('click', () => setCameraView('2d'));
document.getElementById('btn-docs').addEventListener('click', () => ui.el.docsDialog.showModal());

// Hardware Tab Controls
document.getElementById('btn-ws-connect').addEventListener('click', () => {
  hal.connectWebSocket(document.getElementById('ws-url').value.trim());
});
document.getElementById('btn-ws-sim').addEventListener('click', () => hal.disconnect());
document.getElementById('btn-export-webots').addEventListener('click', () => {
  downloadTextFile(`aeroclean_${world.presetName}.wbt`, exportWebotsWorld(world));
  ai.log('SUCCESS', 'Exported Webots world (.wbt) for TurtleBot3 + RpLidarA2.');
});
document.getElementById('btn-export-gazebo').addEventListener('click', () => {
  downloadTextFile(`aeroclean_${world.presetName}.world`, exportGazeboWorld(world), 'application/xml');
  ai.log('SUCCESS', 'Exported Gazebo SDF world (.world) with low-GPU lighting.');
});
document.getElementById('btn-export-map').addEventListener('click', () => {
  const payload = slam.exportRosMapPayload();
  downloadTextFile(`aeroclean_slam_${world.presetName}.json`, JSON.stringify(payload, null, 2), 'application/json');
  ai.log('INFO', 'Exported ROS-compatible OccupancyGrid JSON.');
});

// Raycast Floor Clicks & Drag Painting for Maze Builder, No-Go Zone & Spot Clean
const raycaster = new THREE.Raycaster();
const floorPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
const hitPoint = new THREE.Vector3();
let isPainting = false;
let lastPaintedKey = '';

function applyToolAtPointer(e) {
  const rect = canvas.getBoundingClientRect();
  const ndc = new THREE.Vector2(
    ((e.clientX - rect.left) / rect.width) * 2 - 1,
    -((e.clientY - rect.top) / rect.height) * 2 + 1
  );
  raycaster.setFromCamera(ndc, camera);
  if (!raycaster.ray.intersectPlane(floorPlane, hitPoint)) return;
  if (Math.abs(hitPoint.x) > HALF_WORLD || Math.abs(hitPoint.z) > HALF_WORLD) return;

  const cell = worldToGrid(hitPoint.x, hitPoint.z);
  const key = `${cell.r},${cell.c}`;
  if (key === lastPaintedKey) return;
  lastPaintedKey = key;

  if (activeTool === 'WALL') {
    if (world.setCellTruth(cell.r, cell.c, TRUTH_TYPE.WALL)) {
      ai.reset();
    }
  } else if (activeTool === 'ERASE') {
    if (world.setCellTruth(cell.r, cell.c, TRUTH_TYPE.FREE)) {
      ai.reset();
    }
  } else if (activeTool === 'CARPET') {
    if (world.setCellTruth(cell.r, cell.c, TRUTH_TYPE.CARPET)) {
      ai.reset();
    }
  } else if (activeTool === 'START') {
    if (world.setCellTruth(cell.r, cell.c, TRUTH_TYPE.DOCK)) {
      ai.reset();
      toggleTool(null);
      ai.log('INFO', `Moved Start/Dock to (${cell.r}, ${cell.c}).`);
    }
  } else if (activeTool === 'GOAL') {
    if (world.setCellTruth(cell.r, cell.c, TRUTH_TYPE.GOAL)) {
      ai.reset();
      toggleTool(null);
      ai.log('INFO', `Placed Goal Beacon at (${cell.r}, ${cell.c}).`);
    }
  } else if (activeTool === 'NOGO') {
    if (slam.toggleNoGoZone(cell.r, cell.c)) {
      ai.log('WARN', `Toggled No-Go Zone at (${cell.r}, ${cell.c}).`);
      ai.path = [];
    }
  } else if (activeTool === 'SPOT') {
    if (ai.startSpotClean(cell.r, cell.c)) {
      simRunning = true;
      btnPrimary.textContent = 'Pause';
      toggleTool(null);
    }
  }
}

canvas.addEventListener('pointerdown', (e) => {
  if (!activeTool || e.button !== 0) return;
  isPainting = true;
  lastPaintedKey = '';
  applyToolAtPointer(e);
});

canvas.addEventListener('pointermove', (e) => {
  if (!isPainting || !activeTool) return;
  if (activeTool === 'WALL' || activeTool === 'ERASE' || activeTool === 'CARPET') {
    applyToolAtPointer(e);
  }
});

window.addEventListener('pointerup', () => {
  isPainting = false;
  lastPaintedKey = '';
});

// Resize
function onResize() {
  const wrap = canvas.parentElement;
  const w = wrap.clientWidth;
  const h = wrap.clientHeight;
  if (w > 0 && h > 0) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
  }
}
window.addEventListener('resize', onResize);
onResize();

// Expose clean debug hook
window.__VACUUM_DEBUG__ = {
  getMetrics: () => ai.getMetrics(),
  getHal: () => ({ mode: hal.adapterMode, connected: hal.connected, out: hal.packetsOut }),
};

// Render Loop
let lastTime = performance.now();
let fpsSmoothed = 60;

function tick(now) {
  requestAnimationFrame(tick);
  const rawDt = Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;
  if (rawDt > 0) fpsSmoothed = fpsSmoothed * 0.9 + (1 / rawDt) * 0.1;

  const dt = simRunning ? rawDt * simSpeed : 0;

  if (camTween) {
    camera.position.lerp(camTween.pos, Math.min(1, rawDt * 6));
    controls.target.lerp(camTween.target, Math.min(1, rawDt * 6));
    if (camera.position.distanceTo(camTween.pos) < 0.08) camTween = null;
  }
  controls.update();

  if (simRunning) {
    world.stepDynamicObstacles(dt);
  }
  ai.update(dt, simRunning);
  if (coopEnabled) ai2.update(dt, simRunning);
  overlay.update(slam, ai, coopEnabled ? ai2 : null);
  ui.update(ai, slam, hal, fpsSmoothed);

  renderer.render(scene, camera);
}

requestAnimationFrame(tick);
