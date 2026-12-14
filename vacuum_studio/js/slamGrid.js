/**
 * 360-Ray LiDAR Scanner & SLAM Occupancy Grid.
 * Separates ground truth from discovered belief map (`UNKNOWN`, `FREE`, `WALL`,
 * `CARPET`, `CLEANED`, `NOGO`) and builds ROS-compatible map exports.
 */
import {
  CELL_SIZE,
  GRID_SIZE,
  LIDAR_RANGE_CELLS,
  LIDAR_RAYS,
  MAP_STATE,
  METERS_PER_CELL,
  TRUTH_TYPE,
} from './config.js';

export class SlamGrid {
  constructor() {
    this.map = [];
    this.cleanedCount = 0;
    this.exploredCount = 0;
    this.dirty = true;
    this.goalDiscovered = null;
    this.lastScanRanges = [];
    this.reset();
  }

  reset() {
    this.map = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(MAP_STATE.UNKNOWN));
    this.cleanedCount = 0;
    this.exploredCount = 0;
    this.dirty = true;
    this.goalDiscovered = null;
    this.lastScanRanges = new Array(LIDAR_RAYS).fill(LIDAR_RANGE_CELLS * METERS_PER_CELL);
  }

  performLidarScan(robotR, robotC, world, sensorFaultActive = false, sensorNoise = false) {
    if (sensorFaultActive) {
      return { valid: false, newlyExplored: 0 };
    }

    let newlyExplored = 0;
    const step = 0.25;
    const ranges = [];

    for (let i = 0; i < LIDAR_RAYS; i++) {
      if (sensorNoise && Math.random() < 0.02) {
        ranges.push(Number((LIDAR_RANGE_CELLS * METERS_PER_CELL).toFixed(3)));
        continue;
      }
      const angle = (Math.PI * 2 * i) / LIDAR_RAYS;
      const dr = -Math.sin(angle);
      const dc = Math.cos(angle);
      let hitDistCells = LIDAR_RANGE_CELLS;

      for (let d = step; d <= LIDAR_RANGE_CELLS; d += step) {
        const cr = Math.round(robotR + dr * d);
        const cc = Math.round(robotC + dc * d);
        if (cr < 0 || cr >= GRID_SIZE || cc < 0 || cc >= GRID_SIZE) {
          hitDistCells = d;
          break;
        }

        const prev = this.map[cr][cc];
        const truth = world.truthGrid[cr][cc];
        const dynHere = world.dynamicObstacles.some((o) => o.r === cr && o.c === cc);

        if (prev === MAP_STATE.UNKNOWN) {
          this.exploredCount++;
          newlyExplored++;
          this.dirty = true;
          if (truth === TRUTH_TYPE.WALL || truth === TRUTH_TYPE.FURNITURE) {
            this.map[cr][cc] = MAP_STATE.WALL;
          } else if (truth === TRUTH_TYPE.GOAL) {
            this.map[cr][cc] = MAP_STATE.GOAL;
            this.goalDiscovered = { r: cr, c: cc };
          } else if (truth === TRUTH_TYPE.CARPET) {
            this.map[cr][cc] = MAP_STATE.CARPET;
          } else {
            this.map[cr][cc] = MAP_STATE.FREE;
          }
        }

        if (truth === TRUTH_TYPE.WALL || truth === TRUTH_TYPE.FURNITURE || dynHere) {
          hitDistCells = d;
          break;
        }
      }

      const noisyDist = sensorNoise ? Math.max(0.1, hitDistCells + (Math.random() - 0.5) * 0.25) : hitDistCells;
      ranges.push(Number((noisyDist * METERS_PER_CELL).toFixed(3)));
    }

    this.lastScanRanges = ranges;
    return { valid: true, newlyExplored };
  }

  markCleaned(r, c) {
    if (r < 0 || r >= GRID_SIZE || c < 0 || c >= GRID_SIZE) return false;
    const cur = this.map[r][c];
    if (cur === MAP_STATE.WALL || cur === MAP_STATE.NOGO) return false;
    if (cur === MAP_STATE.UNKNOWN) {
      this.exploredCount++;
    }
    if (cur !== MAP_STATE.CLEANED) {
      this.map[r][c] = MAP_STATE.CLEANED;
      this.cleanedCount++;
      this.dirty = true;
      return true;
    }
    return false;
  }

  toggleNoGoZone(r, c) {
    if (r <= 0 || r >= GRID_SIZE - 1 || c <= 0 || c >= GRID_SIZE - 1) return false;
    const cur = this.map[r][c];
    if (cur === MAP_STATE.WALL) return false;
    if (cur === MAP_STATE.NOGO) {
      this.map[r][c] = MAP_STATE.FREE;
    } else {
      if (cur === MAP_STATE.UNKNOWN) this.exploredCount++;
      if (cur === MAP_STATE.CLEANED) this.cleanedCount = Math.max(0, this.cleanedCount - 1);
      this.map[r][c] = MAP_STATE.NOGO;
    }
    this.dirty = true;
    return true;
  }

  isPassable(r, c) {
    if (r < 0 || r >= GRID_SIZE || c < 0 || c >= GRID_SIZE) return false;
    const s = this.map[r][c];
    return s !== MAP_STATE.WALL && s !== MAP_STATE.NOGO;
  }

  exportRosMapPayload() {
    // ROS OccupancyGrid convention: -1=unknown, 0=free, 100=occupied
    const data = [];
    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const s = this.map[r][c];
        if (s === MAP_STATE.UNKNOWN) data.push(-1);
        else if (s === MAP_STATE.WALL || s === MAP_STATE.NOGO) data.push(100);
        else data.push(0);
      }
    }
    return {
      header: { frame_id: 'map', stamp: new Date().toISOString() },
      info: {
        resolution: METERS_PER_CELL,
        width: GRID_SIZE,
        height: GRID_SIZE,
        origin: { x: -(GRID_SIZE * METERS_PER_CELL) / 2, y: -(GRID_SIZE * METERS_PER_CELL) / 2, theta: 0 },
      },
      data,
    };
  }
}
