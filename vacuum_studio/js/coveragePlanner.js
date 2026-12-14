/**
 * Commercial Autonomous Floor-Care AI:
 * - Phase-unified Frontier SLAM Exploration
 * - Systematic Boustrophedon (zig-zag lane) Coverage Planning
 * - A* Room-to-Room Transit & Dynamic Obstacle Avoidance
 * - Automatic Low-Battery / Completion Return-to-Dock
 */
import {
  CELL_SIZE,
  FULL_BATTERY_PCT,
  GRID_SIZE,
  LOW_BATTERY_PCT,
  MAP_STATE,
  METERS_PER_CELL,
  STATE_COLORS,
  TRUTH_TYPE,
  VACUUM_STATE,
  gridToWorld,
  worldToGrid,
} from './config.js';

const DIRS = [
  [-1, 0],
  [1, 0],
  [0, -1],
  [0, 1],
];

export function astarPlan(start, goal, slam, avoidSet = null, options = {}) {
  if (start.r === goal.r && start.c === goal.c) return [{ ...start }];

  const useHeuristic = options.dijkstra ? 0 : 1;
  const turnPenalty = options.turnPenalty ?? 0.18;
  const carpetPenalty = options.carpetPenalty ?? 0.65;
  const key = (r, c) => r * GRID_SIZE + c;
  const gScore = new Float32Array(GRID_SIZE * GRID_SIZE).fill(Infinity);
  const cameFrom = new Int32Array(GRID_SIZE * GRID_SIZE).fill(-1);
  const closed = new Uint8Array(GRID_SIZE * GRID_SIZE);

  const startKey = key(start.r, start.c);
  const goalKey = key(goal.r, goal.c);
  gScore[startKey] = 0;

  const h0 = useHeuristic * (Math.abs(goal.r - start.r) + Math.abs(goal.c - start.c));
  const open = [{ k: startKey, r: start.r, c: start.c, f: h0, dir: -1 }];
  let nodesExpanded = 0;

  while (open.length > 0) {
    let bestIdx = 0;
    for (let i = 1; i < open.length; i++) {
      if (open[i].f < open[bestIdx].f) bestIdx = i;
    }
    const cur = open.splice(bestIdx, 1)[0];
    if (closed[cur.k]) continue;
    nodesExpanded++;
    if (cur.k === goalKey) {
      const path = [];
      let t = goalKey;
      while (t !== -1) {
        path.push({ r: Math.floor(t / GRID_SIZE), c: t % GRID_SIZE });
        t = cameFrom[t];
      }
      path.reverse();
      path.nodesExpanded = nodesExpanded;
      return path;
    }
    closed[cur.k] = 1;

    for (let d = 0; d < 4; d++) {
      const nr = cur.r + DIRS[d][0];
      const nc = cur.c + DIRS[d][1];
      if (!slam.isPassable(nr, nc)) continue;
      if (avoidSet && avoidSet.has(`${nr},${nc}`) && !(nr === goal.r && nc === goal.c)) continue;

      const nk = key(nr, nc);
      if (closed[nk]) continue;

      let cost = 1.0;
      if (slam.map[nr][nc] === MAP_STATE.UNKNOWN) cost += 0.5;
      if (slam.map[nr][nc] === MAP_STATE.CARPET) cost += carpetPenalty;
      if (cur.dir !== -1 && cur.dir !== d) cost += turnPenalty;

      const tg = gScore[cur.k] + cost;
      if (tg < gScore[nk]) {
        gScore[nk] = tg;
        cameFrom[nk] = cur.k;
        const h = useHeuristic * (Math.abs(goal.r - nr) + Math.abs(goal.c - nc));
        open.push({
          k: nk,
          r: nr,
          c: nc,
          f: tg + h,
          dir: d,
        });
      }
    }
  }
  return [];
}

export function computeTrueOptimalPath(world) {
  if (!world.hasGoal) return [];
  const start = world.dockCell;
  const goal = world.goalCell;
  const key = (r, c) => r * GRID_SIZE + c;
  const gScore = new Float32Array(GRID_SIZE * GRID_SIZE).fill(Infinity);
  const cameFrom = new Int32Array(GRID_SIZE * GRID_SIZE).fill(-1);
  const closed = new Uint8Array(GRID_SIZE * GRID_SIZE);
  const sk = key(start.r, start.c);
  const gk = key(goal.r, goal.c);
  gScore[sk] = 0;
  const open = [{ k: sk, r: start.r, c: start.c, f: Math.abs(goal.r - start.r) + Math.abs(goal.c - start.c) }];

  while (open.length > 0) {
    let bi = 0;
    for (let i = 1; i < open.length; i++) if (open[i].f < open[bi].f) bi = i;
    const cur = open.splice(bi, 1)[0];
    if (closed[cur.k]) continue;
    if (cur.k === gk) {
      const path = [];
      let t = gk;
      while (t !== -1) {
        path.push({ r: Math.floor(t / GRID_SIZE), c: t % GRID_SIZE });
        t = cameFrom[t];
      }
      path.reverse();
      return path;
    }
    closed[cur.k] = 1;
    for (const [dr, dc] of DIRS) {
      const nr = cur.r + dr;
      const nc = cur.c + dc;
      if (!world.isPassableTruth(nr, nc)) continue;
      const nk = key(nr, nc);
      if (closed[nk]) continue;
      const tg = gScore[cur.k] + 1;
      if (tg < gScore[nk]) {
        gScore[nk] = tg;
        cameFrom[nk] = cur.k;
        open.push({ k: nk, r: nr, c: nc, f: tg + Math.abs(goal.r - nr) + Math.abs(goal.c - nc) });
      }
    }
  }
  return [];
}

export class VacuumAutonomousAI {
  constructor(world, slam, model, hardwareBridge, options = {}) {
    this.world = world;
    this.slam = slam;
    this.model = model;
    this.hal = hardwareBridge;

    this.mode = 'AUTO_CLEAN'; // 'AUTO_CLEAN' | 'EXPLORE_ONLY' | 'SPOT_CLEAN' | 'MAZE_SOLVE'
    this.solverAlgo = 'SMART_ASTAR'; // 'SMART_ASTAR' | 'DIJKSTRA' | 'WALL_FOLLOW'
    this.noiseEnabled = false;
    this.sharedClaims = options.sharedClaims || null;
    this.startCellOverride = options.startCellOverride || null;
    this.onSolved = options.onSolved || null;
    this.skipSlamReset = options.skipSlamReset || false;
    this.state = VACUUM_STATE.IDLE;
    this.r = world.dockCell.r;
    this.c = world.dockCell.c;
    this.worldX = 0;
    this.worldZ = 0;
    this.yaw = 0;

    this.speedMps = 0.72; // physical meters/s (~2.05 cells/s)
    this.battery = 100;
    this.suctionPa = 1800;
    this.brushRpm = 0;
    this.distanceMeters = 0;
    this.elapsedSec = 0;
    this.avoidances = 0;
    this.replans = 0;
    this.nodesExpanded = 0;
    this._wfHeading = 3;
    this._pledgeAngle = 0;
    this._pledgeFollowing = false;

    this.laneDir = 1; // Boustrophedon horizontal sweep direction (+1 East, -1 West)
    this.path = [];
    this.pathIdx = 0;
    this.spotQueue = [];
    this.faultTimer = 0;
    this.sensorFault = false;
    this.logs = [];
    this._scanTimer = 0;
    this._avoidCooldown = 0;

    this.reset();
  }

  reset(skipSlamReset = this.skipSlamReset) {
    const startCell = this.startCellOverride || this.world.dockCell;
    this.r = startCell.r;
    this.c = startCell.c;
    const p = gridToWorld(this.r, this.c, 0);
    this.worldX = p.x;
    this.worldZ = p.z;
    this.yaw = 0;

    this.state = VACUUM_STATE.IDLE;
    this.battery = 100;
    this.suctionPa = 0;
    this.brushRpm = 0;
    this.distanceMeters = 0;
    this.elapsedSec = 0;
    this.avoidances = 0;
    this.replans = 0;
    this.nodesExpanded = 0;
    this._wfHeading = 3;
    this._pledgeAngle = 0;
    this._pledgeFollowing = false;
    this.laneDir = 1;
    this.path = [];
    this.pathIdx = 0;
    this.spotQueue = [];
    this.faultTimer = 0;
    this.sensorFault = false;
    this.logs = [];
    this._scanTimer = 0;
    this._avoidCooldown = 0;

    if (!skipSlamReset) this.slam.reset();
    this.slam.performLidarScan(this.r, this.c, this.world, false, this.noiseEnabled);
    this.slam.markCleaned(this.r, this.c);
    this._syncVisuals(0);
    this.log('INFO', 'System ready at charging dock. Awaiting mission command.');
  }

  log(level, message) {
    this.logs.unshift({ time: `${this.elapsedSec.toFixed(1)}s`, level, message });
    if (this.logs.length > 50) this.logs.pop();
  }

  startMission(mode = 'AUTO_CLEAN') {
    this.mode = mode;
    if (
      this.state === VACUUM_STATE.COMPLETE ||
      this.state === VACUUM_STATE.SOLVED ||
      this.state === VACUUM_STATE.CHARGING
    ) {
      if (mode !== 'SPOT_CLEAN') {
        this.path = [];
        this.pathIdx = 0;
      }
    }
    this.state =
      mode === 'EXPLORE_ONLY'
        ? VACUUM_STATE.MAPPING
        : mode === 'MAZE_SOLVE'
          ? VACUUM_STATE.SOLVING
          : mode === 'SPOT_CLEAN'
            ? VACUUM_STATE.SPOT_CLEAN
            : VACUUM_STATE.CLEANING;
    this.log('INFO', `Started ${this.state} cycle.`);
  }

  startSpotClean(targetR, targetC) {
    if (!this.slam.isPassable(targetR, targetC)) return false;
    this.spotQueue = [];
    for (let dr = -1; dr <= 1; dr++) {
      const rowOrder = dr % 2 === 0 ? [-1, 0, 1] : [1, 0, -1];
      for (const dc of rowOrder) {
        const rr = targetR + dr;
        const cc = targetC + dc;
        if (this.slam.isPassable(rr, cc)) this.spotQueue.push({ r: rr, c: cc });
      }
    }
    this.path = astarPlan({ r: this.r, c: this.c }, { r: targetR, c: targetC }, this.slam);
    this.pathIdx = 1;
    this.mode = 'SPOT_CLEAN';
    this.state = VACUUM_STATE.SPOT_CLEAN;
    this.log('INFO', `Spot-clean dispatched to (${targetR}, ${targetC}).`);
    return true;
  }

  returnToDock() {
    this.path = astarPlan({ r: this.r, c: this.c }, this.world.dockCell, this.slam);
    this.pathIdx = 1;
    this.state = VACUUM_STATE.RETURNING;
    this.log('WARN', 'Returning to charging dock via A* optimal route.');
  }

  triggerSensorFault() {
    this.sensorFault = true;
    this.faultTimer = 1.8;
    this.state = VACUUM_STATE.FAULT;
    this.suctionPa = 0;
    this.brushRpm = 0;
    this.log('FAULT', 'LiDAR telemetry dropout detected. Halting motion & running self-diagnostic...');
  }

  update(dt, running) {
    if (!running) {
      this._emitHalTelemetry(0, 0);
      return;
    }

    this.elapsedSec += dt;
    if (this._avoidCooldown > 0) this._avoidCooldown -= dt;

    // 1. Sensor Fault Recovery State
    if (this.sensorFault) {
      this.faultTimer -= dt;
      if (this.faultTimer <= 0) {
        this.sensorFault = false;
        this.slam.performLidarScan(this.r, this.c, this.world, false);
        this.path = [];
        this.state =
          this.mode === 'EXPLORE_ONLY'
            ? VACUUM_STATE.MAPPING
            : this.mode === 'MAZE_SOLVE'
              ? VACUUM_STATE.SOLVING
              : VACUUM_STATE.CLEANING;
        this.log('SUCCESS', 'LiDAR array recalibrated and verified. Resuming autonomous cycle.');
      }
      this._syncVisuals(dt);
      this._emitHalTelemetry(0, 0);
      return;
    }

    // 2. Charging State
    if (this.state === VACUUM_STATE.CHARGING) {
      this.suctionPa = 0;
      this.brushRpm = 0;
      this.battery = Math.min(100, this.battery + dt * 18);
      if (this.battery >= FULL_BATTERY_PCT) {
        this.state = VACUUM_STATE.COMPLETE;
        this.log('SUCCESS', 'Battery charged to 98%+. Ready for next schedule.');
      }
      this._syncVisuals(dt);
      this._emitHalTelemetry(0, 0);
      return;
    }

    if (
      this.state === VACUUM_STATE.IDLE ||
      this.state === VACUUM_STATE.COMPLETE ||
      this.state === VACUUM_STATE.SOLVED
    ) {
      this.suctionPa = 0;
      this.brushRpm = 0;
      this._syncVisuals(dt);
      this._emitHalTelemetry(0, 0);
      return;
    }

    // 3. Periodic LiDAR SLAM Scan
    this._scanTimer += dt;
    if (this._scanTimer >= 0.18) {
      this._scanTimer = 0;
      const prevGoal = this.slam.goalDiscovered;
      this.slam.performLidarScan(this.r, this.c, this.world, false, this.noiseEnabled);
      if (this.mode === 'MAZE_SOLVE' && !prevGoal && this.slam.goalDiscovered) {
        this.log('SUCCESS', `Goal Beacon spotted by LiDAR at (${this.slam.goalDiscovered.r}, ${this.slam.goalDiscovered.c})! Computing optimal A* route.`);
        this.path = [];
      }
    }

    // 4. Low Battery Auto-Dock Trigger
    if (this.battery <= LOW_BATTERY_PCT && this.state !== VACUUM_STATE.RETURNING) {
      this.log('WARN', `Battery low (${this.battery.toFixed(0)}%). Initiating autonomous Return-to-Dock.`);
      this.returnToDock();
    }

    // 5. Dynamic Obstacle Check ahead on active path
    if (this.path && this.pathIdx < this.path.length && this._avoidCooldown <= 0) {
      const look = this.path.slice(this.pathIdx, this.pathIdx + 2);
      const threat = this.world.dynamicObstacles.find((o) =>
        look.some((cell) => Math.abs(o.r - cell.r) + Math.abs(o.c - cell.c) <= 1)
      );
      if (threat) {
        const goal = this.path[this.path.length - 1];
        const avoid = new Set([`${threat.r},${threat.c}`, `${threat.r + threat.dr},${threat.c + threat.dc}`]);
        const reroute = astarPlan({ r: this.r, c: this.c }, goal, this.slam, avoid);
        this.avoidances++;
        this._avoidCooldown = 0.7;
        if (reroute.length >= 2) {
          this.path = reroute;
          this.pathIdx = 1;
          this.log('WARN', `Dynamic obstacle (${threat.id}) detected -> A* detour planned.`);
        } else {
          this.log('WARN', `Yielding briefly to obstacle (${threat.id}) in narrow corridor.`);
          this._emitHalTelemetry(0, 0);
          return;
        }
      }
    }

    // 6. Plan Next Move if path exhausted
    if (!this.path || this.pathIdx >= this.path.length) {
      if (this.state === VACUUM_STATE.RETURNING) {
        if (this.r === this.world.dockCell.r && this.c === this.world.dockCell.c) {
          this.state = this.battery < FULL_BATTERY_PCT ? VACUUM_STATE.CHARGING : VACUUM_STATE.COMPLETE;
          this.log('SUCCESS', 'Docked cleanly at charging base.');
          this._emitHalTelemetry(0, 0);
          return;
        }
        this.returnToDock();
      } else if (this.mode === 'SPOT_CLEAN') {
        this._advanceSpotClean();
      } else if (this.mode === 'MAZE_SOLVE') {
        this._planMazeSolveStep();
      } else if (this.mode === 'EXPLORE_ONLY') {
        this._planFrontierStep();
      } else {
        this._planBoustrophedonStep();
      }
    }

    // 7. Execute Continuous Motion along current waypoint
    if (!this.path || this.pathIdx >= this.path.length) {
      this._syncVisuals(dt);
      this._emitHalTelemetry(0, 0);
      return;
    }

    const nextCell = this.path[this.pathIdx];
    // Safety check against newly placed No-Go or walls
    if (!this.slam.isPassable(nextCell.r, nextCell.c)) {
      this.path = [];
      this._emitHalTelemetry(0, 0);
      return;
    }

    const target = gridToWorld(nextCell.r, nextCell.c, 0);
    const dx = target.x - this.worldX;
    const dz = target.z - this.worldZ;
    const dist = Math.hypot(dx, dz);

    if (dist < 0.04) {
      this.worldX = target.x;
      this.worldZ = target.z;
      this.r = nextCell.r;
      this.c = nextCell.c;
      this.pathIdx++;
      if (this.state === VACUUM_STATE.CLEANING || this.state === VACUUM_STATE.SPOT_CLEAN) {
        this.slam.markCleaned(this.r, this.c);
      }
      if (
        this.mode === 'MAZE_SOLVE' &&
        this.state === VACUUM_STATE.SOLVING &&
        this.world.hasGoal &&
        this.r === this.world.goalCell.r &&
        this.c === this.world.goalCell.c
      ) {
        this.state = VACUUM_STATE.SOLVED;
        this.path = [];
        this.log(
          'SUCCESS',
          `Maze solved in ${this.elapsedSec.toFixed(1)}s (${this.distanceMeters.toFixed(1)}m traveled, ${this.avoidances} detours).`
        );
        if (this.onSolved) this.onSolved(this);
      }
      this._emitHalTelemetry(0, 0);
      return;
    }

    const desiredYaw = Math.atan2(dx, dz);
    let yawDiff = desiredYaw - this.yaw;
    while (yawDiff > Math.PI) yawDiff -= Math.PI * 2;
    while (yawDiff < -Math.PI) yawDiff += Math.PI * 2;
    const angularVel = Math.max(-3.0, Math.min(3.0, yawDiff * 8.0));
    this.yaw += yawDiff * Math.min(1, dt * 11);

    // Physical speed conversion (with optional carpet wheel slip)
    const onCarpetSlip = this.noiseEnabled && this.world.truthGrid[this.r]?.[this.c] === TRUTH_TYPE.CARPET;
    const slipMult = onCarpetSlip ? 0.8 : 1.0;
    const worldSpeed = ((this.speedMps * slipMult) / METERS_PER_CELL) * CELL_SIZE;
    const step = Math.min(dist, worldSpeed * dt);
    this.worldX += (dx / dist) * step;
    this.worldZ += (dz / dist) * step;
    if (onCarpetSlip) this.yaw += (Math.random() - 0.5) * 0.04;
    const stepMeters = (step / CELL_SIZE) * METERS_PER_CELL;
    this.distanceMeters += stepMeters;

    const gpos = worldToGrid(this.worldX, this.worldZ);
    this.r = gpos.r;
    this.c = gpos.c;

    // Adaptive Carpet Suction Boost
    const onCarpet = this.world.truthGrid[this.r][this.c] === TRUTH_TYPE.CARPET;
    if (this.state === VACUUM_STATE.CLEANING || this.state === VACUUM_STATE.SPOT_CLEAN) {
      this.suctionPa = onCarpet ? 3500 : 1800;
      this.brushRpm = onCarpet ? 320 : 240;
    } else {
      this.suctionPa = 600;
      this.brushRpm = 120;
    }

    const drainMult = onCarpet ? 1.45 : 1.0;
    this.battery = Math.max(2, this.battery - stepMeters * 0.42 * drainMult);

    this._syncVisuals(dt, step);
    this._emitHalTelemetry(this.speedMps, angularVel);
  }

  _planFrontierStep() {
    const frontier = this._findNearestTarget((r, c) => {
      if (!this.slam.isPassable(r, c) || this.slam.map[r][c] === MAP_STATE.UNKNOWN) return false;
      return DIRS.some(([dr, dc]) => {
        const nr = r + dr;
        const nc = c + dc;
        return nr >= 0 && nr < GRID_SIZE && nc >= 0 && nc < GRID_SIZE && this.slam.map[nr][nc] === MAP_STATE.UNKNOWN;
      });
    });

    if (frontier) {
      this.path = frontier;
      this.pathIdx = 1;
    } else {
      this.log('SUCCESS', 'Full floorplan SLAM map acquired. Returning to dock.');
      this.returnToDock();
    }
  }

  _planMazeSolveStep() {
    if (!this.world.hasGoal) {
      this.log('WARN', 'No Goal Beacon placed. Switching to Frontier SLAM exploration.');
      this._planFrontierStep();
      return;
    }

    if (this.r === this.world.goalCell.r && this.c === this.world.goalCell.c) {
      this.state = VACUUM_STATE.SOLVED;
      this.log('SUCCESS', `Maze solved in ${this.elapsedSec.toFixed(1)}s (${this.distanceMeters.toFixed(1)}m).`);
      return;
    }

    if (this.solverAlgo === 'WALL_FOLLOW') {
      this._planWallFollowStep();
      return;
    }

    const useDijkstra = this.solverAlgo === 'DIJKSTRA';
    if (this.slam.goalDiscovered) {
      const direct = astarPlan(
        { r: this.r, c: this.c },
        this.slam.goalDiscovered,
        this.slam,
        null,
        { dijkstra: useDijkstra, turnPenalty: 0.22, carpetPenalty: 0.65 }
      );
      if (direct.nodesExpanded) this.nodesExpanded += direct.nodesExpanded;
      this.replans++;
      if (direct.length >= 2) {
        this.path = direct;
        this.pathIdx = 1;
        return;
      }
    }

    // Information-gain frontier selection: balances proximity vs unexplored corridor gain
    const frontier = this._findBestMazeFrontier();
    if (frontier) {
      this.replans++;
      this.path = frontier;
      this.pathIdx = 1;
    } else {
      this.state = VACUUM_STATE.IDLE;
      this.log('FAULT', 'Maze unsolvable: Goal Beacon is unreachable from Start.');
    }
  }

  _planWallFollowStep() {
    // Pledge's Algorithm: moves straight along preferred heading (East=3) when pledgeAngle === 0,
    // otherwise follows right-hand wall while tracking cumulative 90-degree turns to escape loops.
    // DIRS = [[-1,0] N(0), [1,0] S(1), [0,-1] W(2), [0,1] E(3)]
    const rightOf = [3, 2, 0, 1];
    const leftOf = [2, 3, 1, 0];
    const backOf = [1, 0, 3, 2];
    const isFree = (r, c) =>
      this.slam.isPassable(r, c) && !this.world.dynamicObstacles.some((o) => o.r === r && o.c === c);

    if (!this._pledgeFollowing || this._pledgeAngle === 0) {
      const pref = 3; // East
      const nr = this.r + DIRS[pref][0];
      const nc = this.c + DIRS[pref][1];
      if (isFree(nr, nc)) {
        this._wfHeading = pref;
        this._pledgeFollowing = false;
        this._pledgeAngle = 0;
        this.path = [{ r: this.r, c: this.c }, { r: nr, c: nc }];
        this.pathIdx = 1;
        return;
      }
      this._pledgeFollowing = true;
    }

    const candidates = [
      { h: rightOf[this._wfHeading], delta: -1 },
      { h: this._wfHeading, delta: 0 },
      { h: leftOf[this._wfHeading], delta: 1 },
      { h: backOf[this._wfHeading], delta: 2 },
    ];
    for (const { h, delta } of candidates) {
      const nr = this.r + DIRS[h][0];
      const nc = this.c + DIRS[h][1];
      if (isFree(nr, nc)) {
        this._wfHeading = h;
        this._pledgeAngle += delta;
        if (this._pledgeAngle === 0 && h === 3) this._pledgeFollowing = false;
        this.path = [{ r: this.r, c: this.c }, { r: nr, c: nc }];
        this.pathIdx = 1;
        return;
      }
    }
  }

  _findBestMazeFrontier() {
    const visited = new Uint8Array(GRID_SIZE * GRID_SIZE);
    const parent = new Int32Array(GRID_SIZE * GRID_SIZE).fill(-1);
    const dist = new Int32Array(GRID_SIZE * GRID_SIZE).fill(0);
    const key = (r, c) => r * GRID_SIZE + c;
    const queue = [{ r: this.r, c: this.c }];
    visited[key(this.r, this.c)] = 1;

    let bestScore = Infinity;
    let bestKey = -1;

    if (this.sharedClaims && this.sharedClaims.size > 0) {
      for (const kStr of Array.from(this.sharedClaims)) {
        const [cr, cc] = kStr.split(',').map(Number);
        const hasUnk = DIRS.some(([dr, dc]) => {
          const nr = cr + dr;
          const nc = cc + dc;
          return nr >= 0 && nr < GRID_SIZE && nc >= 0 && nc < GRID_SIZE && this.slam.map[nr][nc] === MAP_STATE.UNKNOWN;
        });
        if (!hasUnk) this.sharedClaims.delete(kStr);
      }
    }

    while (queue.length > 0) {
      const cur = queue.shift();
      const ck = key(cur.r, cur.c);
      const d = dist[ck];

      if (!(cur.r === this.r && cur.c === this.c)) {
        let unknownAdj = 0;
        for (const [dr, dc] of DIRS) {
          const nr = cur.r + dr;
          const nc = cur.c + dc;
          if (nr >= 0 && nr < GRID_SIZE && nc >= 0 && nc < GRID_SIZE && this.slam.map[nr][nc] === MAP_STATE.UNKNOWN) {
            unknownAdj++;
          }
        }
        if (unknownAdj > 0) {
          const claimPenalty = this.sharedClaims && this.sharedClaims.has(`${cur.r},${cur.c}`) ? 12 : 0;
          const score = (this.solverAlgo === 'DIJKSTRA' ? d : d - unknownAdj * 0.9) + claimPenalty;
          if (score < bestScore) {
            bestScore = score;
            bestKey = ck;
          }
          if (this.solverAlgo === 'DIJKSTRA' && claimPenalty === 0) break;
          if (d > bestScore + 6) break;
        }
      }

      for (const [dr, dc] of DIRS) {
        const nr = cur.r + dr;
        const nc = cur.c + dc;
        if (!this.slam.isPassable(nr, nc)) continue;
        if (this.slam.map[nr][nc] === MAP_STATE.UNKNOWN) continue;
        const nk = key(nr, nc);
        if (visited[nk]) continue;
        visited[nk] = 1;
        parent[nk] = ck;
        dist[nk] = d + 1;
        queue.push({ r: nr, c: nc });
      }
    }

    if (bestKey === -1) return null;
    const path = [];
    let k = bestKey;
    while (k !== -1) {
      path.push({ r: Math.floor(k / GRID_SIZE), c: k % GRID_SIZE });
      k = parent[k];
    }
    path.reverse();
    if (this.sharedClaims && path.length > 0) {
      const target = path[path.length - 1];
      this.sharedClaims.add(`${target.r},${target.c}`);
    }
    return path;
  }

  _planBoustrophedonStep() {
    // 1. Try continuing straight along current horizontal sweep lane
    const straight = { r: this.r, c: this.c + this.laneDir };
    if (this._isUncleanedPassable(straight.r, straight.c)) {
      this.path = [{ r: this.r, c: this.c }, straight];
      this.pathIdx = 1;
      return;
    }

    // 2. Try stepping down or up 1 row to start the reverse boustrophedon lane
    for (const dr of [1, -1]) {
      const stepRow = { r: this.r + dr, c: this.c };
      if (this._isUncleanedPassable(stepRow.r, stepRow.c)) {
        this.laneDir = -this.laneDir;
        this.path = [{ r: this.r, c: this.c }, stepRow];
        this.pathIdx = 1;
        return;
      }
    }

    // 3. Current pocket finished -> A* transit to nearest uncleaned cell or frontier
    const nearestUncleaned = this._findNearestTarget((r, c) => this._isUncleanedPassable(r, c));
    if (nearestUncleaned) {
      this.path = nearestUncleaned;
      this.pathIdx = 1;
      return;
    }

    // 4. Check remaining frontiers just in case
    const frontier = this._findNearestTarget((r, c) => {
      if (!this.slam.isPassable(r, c) || this.slam.map[r][c] === MAP_STATE.UNKNOWN) return false;
      return DIRS.some(([dr, dc]) => {
        const nr = r + dr;
        const nc = c + dc;
        return nr >= 0 && nr < GRID_SIZE && nc >= 0 && nc < GRID_SIZE && this.slam.map[nr][nc] === MAP_STATE.UNKNOWN;
      });
    });
    if (frontier) {
      this.path = frontier;
      this.pathIdx = 1;
      return;
    }

    this.log('SUCCESS', '100% reachable floor coverage achieved. Returning to dock.');
    this.returnToDock();
  }

  _advanceSpotClean() {
    while (this.spotQueue.length > 0) {
      const nextSpot = this.spotQueue.shift();
      if (this.slam.isPassable(nextSpot.r, nextSpot.c)) {
        const p = astarPlan({ r: this.r, c: this.c }, nextSpot, this.slam);
        if (p.length >= 2) {
          this.path = p;
          this.pathIdx = 1;
          return;
        }
      }
    }
    this.log('SUCCESS', 'Spot clean patch completed. Returning to dock.');
    this.returnToDock();
  }

  _isUncleanedPassable(r, c) {
    if (r < 0 || r >= GRID_SIZE || c < 0 || c >= GRID_SIZE) return false;
    const s = this.slam.map[r][c];
    return s === MAP_STATE.FREE || s === MAP_STATE.CARPET;
  }

  _findNearestTarget(predicate) {
    // Fast BFS on known passable grid to find closest matching cell, then return path
    const visited = new Uint8Array(GRID_SIZE * GRID_SIZE);
    const parent = new Int32Array(GRID_SIZE * GRID_SIZE).fill(-1);
    const key = (r, c) => r * GRID_SIZE + c;
    const queue = [{ r: this.r, c: this.c }];
    visited[key(this.r, this.c)] = 1;

    if (this.sharedClaims && this.sharedClaims.size > 0) {
      for (const kStr of Array.from(this.sharedClaims)) {
        const [cr, cc] = kStr.split(',').map(Number);
        const hasUnk = DIRS.some(([dr, dc]) => {
          const nr = cr + dr;
          const nc = cc + dc;
          return nr >= 0 && nr < GRID_SIZE && nc >= 0 && nc < GRID_SIZE && this.slam.map[nr][nc] === MAP_STATE.UNKNOWN;
        });
        if (!hasUnk) this.sharedClaims.delete(kStr);
      }
    }

    while (queue.length > 0) {
      const cur = queue.shift();
      if (!(cur.r === this.r && cur.c === this.c) && predicate(cur.r, cur.c)) {
        const path = [];
        let k = key(cur.r, cur.c);
        while (k !== -1) {
          path.push({ r: Math.floor(k / GRID_SIZE), c: k % GRID_SIZE });
          k = parent[k];
        }
        path.reverse();
        return path;
      }

      for (const [dr, dc] of DIRS) {
        const nr = cur.r + dr;
        const nc = cur.c + dc;
        if (!this.slam.isPassable(nr, nc)) continue;
        if (this.slam.map[nr][nc] === MAP_STATE.UNKNOWN) continue;
        const nk = key(nr, nc);
        if (visited[nk]) continue;
        visited[nk] = 1;
        parent[nk] = key(cur.r, cur.c);
        queue.push({ r: nr, c: nc });
      }
    }
    return null;
  }

  _syncVisuals(dt, stepMoved = 0) {
    this.model.root.position.set(this.worldX, 0, this.worldZ);
    this.model.root.rotation.y = this.yaw;

    const hexStr = STATE_COLORS[this.state] || '#14b8a6';
    this.model.ledMat.color.set(hexStr);

    if (!this.sensorFault) {
      this.model.lidarHead.rotation.y += dt * 7.5;
      this.model.lidarHead.visible = true;
    } else {
      this.model.lidarHead.visible = false;
    }

    if (this.brushRpm > 0) {
      this.model.brushes[0].rotation.y += dt * 11;
      this.model.brushes[1].rotation.y -= dt * 11;
    }

    if (stepMoved > 0) {
      this.model.leftWheel.rotation.x += stepMoved * 14;
      this.model.rightWheel.rotation.x += stepMoved * 14;
    }
  }

  _emitHalTelemetry(linearVel, angularVel) {
    const physX = Number((this.worldX * (METERS_PER_CELL / CELL_SIZE)).toFixed(3));
    const physY = Number((-this.worldZ * (METERS_PER_CELL / CELL_SIZE)).toFixed(3));
    this.hal.publishFrame({
      cmd_vel: {
        linear_x: Number(linearVel.toFixed(3)),
        angular_z: Number(angularVel.toFixed(3)),
        suction_pa: this.suctionPa,
        brush_rpm: this.brushRpm,
      },
      odom: {
        x: physX,
        y: physY,
        theta: Number(this.yaw.toFixed(3)),
        battery_pct: Number(this.battery.toFixed(1)),
        state: this.state,
      },
      scan_sample: this.slam.lastScanRanges.slice(0, 8),
    });
  }

  getMetrics() {
    const cleanable = Math.max(1, this.world.totalCleanableCells);
    const cleanedPct = Math.min(100, (this.slam.cleanedCount / cleanable) * 100);
    const mappedPct = Math.min(100, (this.slam.exploredCount / (GRID_SIZE * GRID_SIZE)) * 100);
    return {
      state: this.state,
      mode: this.mode,
      cleanedPct,
      mappedPct,
      battery: this.battery,
      suctionPa: this.suctionPa,
      brushRpm: this.brushRpm,
      distanceMeters: this.distanceMeters,
      areaSqM: this.slam.cleanedCount * METERS_PER_CELL * METERS_PER_CELL,
      elapsedSec: this.elapsedSec,
      avoidances: this.avoidances,
      replans: this.replans,
      nodesExpanded: this.nodesExpanded,
      pose: { r: this.r, c: this.c },
    };
  }
}
