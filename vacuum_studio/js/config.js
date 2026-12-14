/**
 * AeroClean Studio — Central Configuration & Physical Scale Constants.
 * Grid: 28x28 cells, 0.35 m physical resolution (0.70 world units/cell).
 */

export const MAX_GRID_SIZE = 52;
export let GRID_SIZE = 28;
export const CELL_SIZE = 0.7;         // Three.js world units per grid cell
export const METERS_PER_CELL = 0.35;  // Physical calibration for ROS/Hardware telemetry
export let HALF_WORLD = (GRID_SIZE * CELL_SIZE) / 2;

export function setGridSize(n) {
  const clamped = Math.max(20, Math.min(MAX_GRID_SIZE, Math.round(n)));
  GRID_SIZE = clamped;
  HALF_WORLD = (GRID_SIZE * CELL_SIZE) / 2;
  return GRID_SIZE;
}

export const TRUTH_TYPE = {
  FREE: 0,
  WALL: 1,
  FURNITURE: 2,
  CARPET: 3,
  DOCK: 4,
  GOAL: 5,
};

export const MAP_STATE = {
  UNKNOWN: 0,
  FREE: 1,
  WALL: 2,
  CARPET: 3,
  CLEANED: 4,
  NOGO: 5,
  GOAL: 6,
};

export const VACUUM_STATE = {
  IDLE: 'IDLE',
  MAPPING: 'SLAM MAPPING',
  CLEANING: 'AUTO CLEANING',
  SOLVING: 'MAZE SOLVING',
  SPOT_CLEAN: 'SPOT CLEAN',
  AVOIDING: 'OBSTACLE AVOIDANCE',
  RETURNING: 'RETURNING TO DOCK',
  CHARGING: 'DOCKED / CHARGING',
  COMPLETE: 'CYCLE COMPLETE',
  SOLVED: 'MAZE SOLVED',
  FAULT: 'SENSOR FAULT',
};

export const STATE_COLORS = {
  [VACUUM_STATE.IDLE]: '#64748b',
  [VACUUM_STATE.MAPPING]: '#38bdf8',
  [VACUUM_STATE.CLEANING]: '#14b8a6',
  [VACUUM_STATE.SOLVING]: '#a855f7',
  [VACUUM_STATE.SPOT_CLEAN]: '#a78bfa',
  [VACUUM_STATE.AVOIDING]: '#f59e0b',
  [VACUUM_STATE.RETURNING]: '#f59e0b',
  [VACUUM_STATE.CHARGING]: '#22c55e',
  [VACUUM_STATE.COMPLETE]: '#22c55e',
  [VACUUM_STATE.SOLVED]: '#22c55e',
  [VACUUM_STATE.FAULT]: '#ef4444',
};

export const LIDAR_RANGE_CELLS = 7;   // ~2.45 m simulated LiDAR radius
export const LIDAR_RAYS = 60;         // 6-degree angular resolution
export const LOW_BATTERY_PCT = 20;
export const FULL_BATTERY_PCT = 98;

export function gridToWorld(r, c, y = 0) {
  return {
    x: (c + 0.5) * CELL_SIZE - HALF_WORLD,
    y,
    z: (r + 0.5) * CELL_SIZE - HALF_WORLD,
  };
}

export function worldToGrid(x, z) {
  const c = Math.floor((x + HALF_WORLD) / CELL_SIZE);
  const r = Math.floor((z + HALF_WORLD) / CELL_SIZE);
  return {
    r: Math.max(0, Math.min(GRID_SIZE - 1, r)),
    c: Math.max(0, Math.min(GRID_SIZE - 1, c)),
  };
}
