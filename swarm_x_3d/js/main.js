/**
 * SWARM-X 3D Main Entrypoint & Render Loop.
 * Optimized for Windows 11 + Intel integrated graphics:
 * - No real-time shadow maps
 * - Pixel ratio capped at 1.5
 * - Responsive resize handling
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { SwarmRescueChallenge } from './challenge.js';
import { SwarmCoordinator } from './swarmAI.js';
import { DashboardUI } from './ui.js';
import { SwarmVisualizer } from './visualization.js';
import { DisasterWorld } from './world.js';

const canvas = document.getElementById('swarm-canvas');
const renderer = new THREE.WebGLRenderer({
  canvas,
  antialias: true,
  powerPreference: 'high-performance',
});
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
renderer.shadowMap.enabled = false;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x050a14);
scene.fog = new THREE.Fog(0x050a14, 52, 115);

const camera = new THREE.PerspectiveCamera(50, 1, 0.5, 180);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.47;
controls.minDistance = 10;
controls.maxDistance = 85;

// Lightweight 3-point lighting (no shadow maps)
const ambient = new THREE.AmbientLight(0x8bb4e6, 0.75);
const hemi = new THREE.HemisphereLight(0x6ad4ff, 0x0b1526, 0.55);
const dirLight = new THREE.DirectionalLight(0xffffff, 0.85);
dirLight.position.set(25, 42, 20);
scene.add(ambient, hemi, dirLight);

// Subsystems
let currentSeed = 2026;
const world = new DisasterWorld(scene);
world.build(currentSeed);

const swarm = new SwarmCoordinator(scene, world);
swarm.initFleet();

const visualizer = new SwarmVisualizer(scene, swarm);
const ui = new DashboardUI();

let running = true;
let simSpeed = 1.0;

const challenge = new SwarmRescueChallenge(world, swarm, (stats) => {
  ui.showMissionReport(stats);
});

// Camera Preset Modes
let cameraTween = null;

function setCameraMode(mode) {
  const perspBtn = document.getElementById('btn-cam-persp');
  const topBtn = document.getElementById('btn-cam-top');
  perspBtn.classList.toggle('active', mode === 'persp');
  topBtn.classList.toggle('active', mode === 'top');

  if (mode === 'top') {
    cameraTween = {
      pos: new THREE.Vector3(0, 56, 0.01),
      target: new THREE.Vector3(0, 0, 0),
    };
  } else {
    cameraTween = {
      pos: new THREE.Vector3(-26, 30, 32),
      target: new THREE.Vector3(0, 0, 0),
    };
  }
}

function focusOnRobot(robotId) {
  const r = swarm.robots.find((item) => item.id === robotId);
  if (!r) return;
  cameraTween = {
    pos: new THREE.Vector3(r.worldX - 8, 12, r.worldZ + 10),
    target: new THREE.Vector3(r.worldX, 0.4, r.worldZ),
  };
}

function resetArena(newSeed = false) {
  if (newSeed) currentSeed += 7;
  challenge.stop();
  world.build(currentSeed);
  swarm.initFleet();
  ui.resetHistory();
  running = true;
  document.getElementById('btn-pause').textContent = 'Pause';
}

// Initial Perspective Pose
camera.position.set(-26, 30, 32);
controls.target.set(0, 0, 0);
controls.update();

// Wire UI Controls
document.getElementById('btn-cam-persp').addEventListener('click', () => setCameraMode('persp'));
document.getElementById('btn-cam-top').addEventListener('click', () => setCameraMode('top'));
document.getElementById('btn-brief').addEventListener('click', () => ui.showSystemBrief());

document.getElementById('btn-start').addEventListener('click', () => {
  running = true;
  document.getElementById('btn-pause').textContent = 'Pause';
  swarm._logEvent('INFO', 'Swarm simulation active.');
});

document.getElementById('btn-pause').addEventListener('click', (e) => {
  running = !running;
  e.target.textContent = running ? 'Pause' : 'Resume';
});

document.getElementById('btn-reset').addEventListener('click', () => resetArena(false));
document.getElementById('btn-new-seed').addEventListener('click', () => resetArena(true));

document.getElementById('btn-challenge').addEventListener('click', () => {
  resetArena(false);
  challenge.start();
});

document.getElementById('btn-add-obs').addEventListener('click', () => {
  const obs = world.addDynamicObstacle();
  if (obs) swarm._logEvent('WARN', `Added moving hazard ${obs.id} at (${obs.r}, ${obs.c}).`);
});

document.getElementById('btn-fail-robot').addEventListener('click', () => {
  swarm.failRobot();
});

document.getElementById('btn-recover-robots').addEventListener('click', () => {
  swarm.recoverAllRobots();
});

document.getElementById('speed-slider').addEventListener('input', (e) => {
  simSpeed = parseFloat(e.target.value);
  document.getElementById('speed-val').textContent = `${simSpeed.toFixed(2).replace(/\.00$/, '.0')}x`;
});

document.getElementById('chk-paths').addEventListener('change', (e) => visualizer.setLayer('paths', e.target.checked));
document.getElementById('chk-coverage').addEventListener('change', (e) => visualizer.setLayer('coverage', e.target.checked));
document.getElementById('chk-radius').addEventListener('change', (e) => visualizer.setLayer('sensorRadius', e.target.checked));
document.getElementById('chk-comms').addEventListener('change', (e) => visualizer.setLayer('commLinks', e.target.checked));

// Responsive Resize
function handleResize() {
  const wrap = canvas.parentElement;
  const w = wrap.clientWidth;
  const h = wrap.clientHeight;
  if (w > 0 && h > 0) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
  }
}
window.addEventListener('resize', handleResize);
handleResize();

// Expose clean debug hook for browser verification without changing behavior
window.__SWARM_DEBUG__ = {
  getAnalytics: () => swarm.getAnalytics(),
  getRobots: () => swarm.robots.map((r) => ({ id: r.id, state: r.state, battery: r.battery, r: r.r, c: r.c })),
  getChallenge: () => ({ active: challenge.active, stage: challenge.stageLabel }),
};

// Main 60 FPS Animation Loop
let lastTime = performance.now();
let elapsed = 0;
let fpsSmoothed = 60;

function animate(now) {
  requestAnimationFrame(animate);
  const rawDt = Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;
  if (rawDt > 0) {
    fpsSmoothed = fpsSmoothed * 0.9 + (1 / rawDt) * 0.1;
  }

  const dt = running ? rawDt * simSpeed : 0;
  elapsed += dt;

  if (cameraTween) {
    camera.position.lerp(cameraTween.pos, Math.min(1, rawDt * 6));
    controls.target.lerp(cameraTween.target, Math.min(1, rawDt * 6));
    if (camera.position.distanceTo(cameraTween.pos) < 0.15) {
      cameraTween = null;
    }
  }
  controls.update();

  if (running) {
    world.stepDynamicObstacles(dt);
    swarm.update(dt, running);
    challenge.update();
  }
  world.animate(elapsed, dt);
  visualizer.update(elapsed);
  ui.update(swarm, challenge, fpsSmoothed, focusOnRobot);

  renderer.render(scene, camera);
}

requestAnimationFrame(animate);
