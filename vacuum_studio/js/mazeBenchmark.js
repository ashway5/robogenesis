/**
 * Headless 3-Algorithm Maze Solver Benchmark Suite.
 * Runs Smart Frontier + Weighted A*, Dijkstra, and Right-Hand Wall Follower
 * on the exact current maze without blocking rendering.
 */
import { GRID_SIZE, METERS_PER_CELL, VACUUM_STATE } from './config.js';
import { VacuumAutonomousAI, computeTrueOptimalPath } from './coveragePlanner.js';
import { SlamGrid } from './slamGrid.js';

function createNullModel() {
  return {
    root: { position: { set() {} }, rotation: { y: 0 } },
    ledMat: { color: { set() {} } },
    lidarHead: { rotation: { y: 0 }, visible: true },
    brushes: [{ rotation: { y: 0 } }, { rotation: { y: 0 } }],
    leftWheel: { rotation: { x: 0 } },
    rightWheel: { rotation: { x: 0 } },
  };
}

const NULL_HAL = { publishFrame() {} };

export async function runMazeBenchmark(world) {
  const optimalPath = computeTrueOptimalPath(world);
  const optimalM = Math.max(0, (optimalPath.length - 1) * METERS_PER_CELL);

  const algos = [
    { id: 'SMART_ASTAR', label: 'Smart Frontier + Weighted A*' },
    { id: 'DIJKSTRA', label: 'Dijkstra / Flood-Fill' },
    { id: 'WALL_FOLLOW', label: 'Pledge Wall Follower' },
  ];

  const results = [];
  for (const algo of algos) {
    await new Promise((r) => setTimeout(r, 0));
    const slam = new SlamGrid();
    const ai = new VacuumAutonomousAI(world, slam, createNullModel(), NULL_HAL);
    ai.solverAlgo = algo.id;
    ai.startMission('MAZE_SOLVE');

    const dt = 0.08;
    const maxSteps = 2200; // up to 176s simulated time
    for (let s = 0; s < maxSteps; s++) {
      ai.update(dt, true);
      if (ai.state === VACUUM_STATE.SOLVED || ai.state === VACUUM_STATE.IDLE) break;
    }

    const m = ai.getMetrics();
    const solved = ai.state === VACUUM_STATE.SOLVED;
    const ratio = solved && optimalM > 0 ? m.distanceMeters / optimalM : null;
    results.push({
      id: algo.id,
      label: algo.label,
      solved,
      timeSec: m.elapsedSec,
      distanceM: m.distanceMeters,
      exploredPct: m.mappedPct,
      replans: m.replans,
      optimalM,
      ratio,
    });
  }

  return { optimalPath, optimalM, gridSize: GRID_SIZE, results };
}
