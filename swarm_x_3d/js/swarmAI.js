/**
 * Cooperative Multi-Robot Swarm Intelligence Coordinator.
 * Handles shared occupancy mapping, frontier & survivor auction allocation,
 * A* navigation, collision avoidance, dynamic obstacle rerouting, battery
 * charging, and autonomous task reassignment upon robot failure.
 */
import * as THREE from 'three';
import {
  BATTERY_FULL_THRESHOLD,
  BATTERY_LOW_THRESHOLD,
  CELL_TYPE,
  COMM_RANGE_WORLD,
  DISCOVERY_STATE,
  GRID_SIZE,
  ROBOT_SPECS,
  gridToWorld,
  worldToGrid,
} from './config.js';
import { astarPath } from './pathfinder.js';
import { createProceduralRobotMesh, updateStatusSprite } from './robotModel.js';

export class SwarmCoordinator {
  constructor(scene, world) {
    this.scene = scene;
    this.world = world;
    this.robotsGroup = new THREE.Group();
    this.scene.add(this.robotsGroup);

    this.robots = [];
    this.sharedExplored = [];
    this.sharedKnownType = [];
    this.exploredCount = 0;
    this.totalCells = GRID_SIZE * GRID_SIZE;

    this.events = [];
    this.commLogs = [];
    this.commPackets = 0;
    this.reassignmentsCount = 0;
    this.avoidancesCount = 0;
    this.simElapsed = 0;

    this._allocTimer = 0;
    this._coverageDirty = true;
  }

  initFleet() {
    while (this.robotsGroup.children.length > 0) {
      this.robotsGroup.remove(this.robotsGroup.children[0]);
    }
    this.robots = [];
    this.sharedExplored = Array.from({ length: GRID_SIZE }, () =>
      Array(GRID_SIZE).fill(DISCOVERY_STATE.UNKNOWN)
    );
    this.sharedKnownType = Array.from({ length: GRID_SIZE }, () =>
      Array(GRID_SIZE).fill(CELL_TYPE.FREE)
    );
    this.exploredCount = 0;
    this.events = [];
    this.commLogs = [];
    this.commPackets = 0;
    this.reassignmentsCount = 0;
    this.avoidancesCount = 0;
    this.simElapsed = 0;
    this._allocTimer = 0;
    this._coverageDirty = true;

    for (const spec of ROBOT_SPECS) {
      const model = createProceduralRobotMesh(spec);
      const startPos = gridToWorld(spec.startCell.r, spec.startCell.c, 0);
      model.root.position.set(startPos.x, 0, startPos.z);
      this.robotsGroup.add(model.root);

      const robot = {
        ...spec,
        model,
        r: spec.startCell.r,
        c: spec.startCell.c,
        worldX: startPos.x,
        worldZ: startPos.z,
        yaw: 0,
        battery: 100,
        distanceTraveled: 0,
        state: 'IDLE', // IDLE | EXPLORING | TO_SURVIVOR | CARRYING | TO_CHARGER | CHARGING | FAILED
        taskLabel: 'Standby',
        targetCell: null,
        assignedSurvivor: null,
        carryingSurvivor: null,
        path: [],
        pathIdx: 0,
        replanCooldown: 0,
        rescueTimer: 0,
        yieldTimer: 0,
      };
      this.robots.push(robot);
      this._scanAround(robot);
    }

    this._logEvent('INFO', 'Swarm fleet (R1–R5) initialized at base staging sector.');
  }

  _logEvent(level, message) {
    const t = this.simElapsed.toFixed(1);
    this.events.unshift({ time: `${t}s`, level, message });
    if (this.events.length > 60) this.events.pop();
  }

  _logComm(fromId, toLabel, msg) {
    this.commPackets++;
    const t = this.simElapsed.toFixed(1);
    this.commLogs.unshift({ time: `${t}s`, fromId, toLabel, msg });
    if (this.commLogs.length > 35) this.commLogs.pop();
  }

  update(dt, running) {
    if (!running) return;
    this.simElapsed += dt;

    // 1. Sensing & shared mapping
    for (const robot of this.robots) {
      if (robot.state === 'FAILED') continue;
      const newlyMapped = this._scanAround(robot);
      if (newlyMapped > 0) {
        this._broadcastMapDelta(robot, newlyMapped);
      }
      this._detectSurvivorsNear(robot);
    }

    // 2. Periodic cooperative task allocation
    this._allocTimer += dt;
    if (this._allocTimer >= 0.45) {
      this._allocTimer = 0;
      this.allocateTasks();
    }

    // 3. Move robots with obstacle & collision avoidance
    for (const robot of this.robots) {
      this._stepRobot(robot, dt);
      this._updateRobotVisuals(robot, dt);
    }
  }

  _scanAround(robot) {
    const rad = robot.sensorRadius;
    let newlyMapped = 0;
    for (let dr = -rad; dr <= rad; dr++) {
      for (let dc = -rad; dc <= rad; dc++) {
        if (dr * dr + dc * dc > rad * rad) continue;
        const nr = robot.r + dr;
        const nc = robot.c + dc;
        if (nr < 0 || nr >= GRID_SIZE || nc < 0 || nc >= GRID_SIZE) continue;
        if (this.sharedExplored[nr][nc] === DISCOVERY_STATE.UNKNOWN) {
          this.sharedExplored[nr][nc] = DISCOVERY_STATE.EXPLORED;
          this.sharedKnownType[nr][nc] = this.world.grid[nr][nc];
          this.exploredCount++;
          newlyMapped++;
          this._coverageDirty = true;
        }
      }
    }
    return newlyMapped;
  }

  _broadcastMapDelta(sender, cellCount) {
    const peers = this._peersInRange(sender).map((p) => p.id);
    if (peers.length > 0) {
      this._logComm(sender.id, peers.join(','), `Shared +${cellCount} mapped cells`);
    }
  }

  _peersInRange(robot) {
    return this.robots.filter((other) => {
      if (other.id === robot.id || other.state === 'FAILED') return false;
      const dx = other.worldX - robot.worldX;
      const dz = other.worldZ - robot.worldZ;
      return dx * dx + dz * dz <= COMM_RANGE_WORLD * COMM_RANGE_WORLD;
    });
  }

  _detectSurvivorsNear(robot) {
    for (const surv of this.world.survivors) {
      if (surv.rescued || surv.detected) continue;
      const d = Math.hypot(surv.r - robot.r, surv.c - robot.c);
      if (d <= robot.sensorRadius + 0.3) {
        surv.detected = true;
        this._logEvent('DISCOVER', `${robot.id} detected survivor ${surv.id} at (${surv.r}, ${surv.c})!`);
        this._logComm(robot.id, 'SWARM', `ALERT ${surv.id} @ (${surv.r},${surv.c})`);
        this.allocateTasks();
      }
    }
  }

  allocateTasks() {
    // Release assignments for any failed or finished robots
    for (const surv of this.world.survivors) {
      if (surv.rescued) {
        surv.assignedTo = null;
        continue;
      }
      if (surv.assignedTo) {
        const owner = this.robots.find((r) => r.id === surv.assignedTo);
        if (!owner || owner.state === 'FAILED') {
          surv.assignedTo = null;
        }
      }
    }

    // Check low battery -> send to charging station
    for (const robot of this.robots) {
      if (robot.state === 'FAILED' || robot.state === 'CHARGING' || robot.state === 'TO_CHARGER') continue;
      if (robot.battery <= BATTERY_LOW_THRESHOLD && !robot.carryingSurvivor) {
        this._assignCharger(robot);
      }
    }

    // Priority 1: Detected unassigned survivors -> market auction across healthy free robots
    const pendingSurvivors = this.world.survivors.filter(
      (s) => s.detected && !s.rescued && !s.assignedTo
    );

    for (const surv of pendingSurvivors) {
      let bestRobot = null;
      let bestScore = Infinity;
      let bestPath = null;

      for (const robot of this.robots) {
        if (
          robot.state === 'FAILED' ||
          robot.state === 'CARRYING' ||
          robot.state === 'TO_SURVIVOR' ||
          robot.state === 'CHARGING' ||
          robot.state === 'TO_CHARGER'
        ) {
          continue;
        }
        const path = astarPath({ r: robot.r, c: robot.c }, { r: surv.r, c: surv.c }, this.sharedKnownType, this.sharedExplored);
        if (path.length === 0) continue;
        const score = path.length - (robot.battery * 0.04);
        if (score < bestScore) {
          bestScore = score;
          bestRobot = robot;
          bestPath = path;
        }
      }

      if (bestRobot && bestPath) {
        // Clear any prior frontier goal
        bestRobot.state = 'TO_SURVIVOR';
        bestRobot.assignedSurvivor = surv;
        surv.assignedTo = bestRobot.id;
        bestRobot.targetCell = { r: surv.r, c: surv.c };
        bestRobot.path = bestPath;
        bestRobot.pathIdx = 1;
        bestRobot.taskLabel = `Rescue ${surv.id}`;
        this._logEvent('TASK', `Assigned ${surv.id} -> ${bestRobot.id} (${bestPath.length - 1} hops).`);
        this._logComm('COORD', bestRobot.id, `Task: Rescue ${surv.id}`);
      }
    }

    // Priority 2: Cooperative frontier exploration for idle robots
    const frontiers = this._collectFrontiers();
    if (frontiers.length === 0) return;

    for (const robot of this.robots) {
      if (robot.state !== 'IDLE' && !(robot.state === 'EXPLORING' && robot.pathIdx >= robot.path.length)) {
        continue;
      }

      let bestFrontier = null;
      let bestCost = Infinity;
      let bestPath = null;

      // Sample candidate frontiers evenly for speed on integrated graphics
      const step = Math.max(1, Math.floor(frontiers.length / 26));
      for (let i = 0; i < frontiers.length; i += step) {
        const fr = frontiers[i];
        // Sector deconfliction: penalize frontiers already targeted by peer robots
        let peerPenalty = 0;
        for (const other of this.robots) {
          if (other.id === robot.id || !other.targetCell || other.state === 'FAILED') continue;
          const distToPeerTarget = Math.hypot(other.targetCell.r - fr.r, other.targetCell.c - fr.c);
          if (distToPeerTarget < 5.5) peerPenalty += (6.0 - distToPeerTarget) * 4.0;
        }

        const manhattan = Math.abs(fr.r - robot.r) + Math.abs(fr.c - robot.c);
        const estCost = manhattan + peerPenalty;
        if (estCost < bestCost) {
          const path = astarPath({ r: robot.r, c: robot.c }, fr, this.sharedKnownType, this.sharedExplored);
          if (path.length >= 2) {
            const fullCost = path.length + peerPenalty;
            if (fullCost < bestCost) {
              bestCost = fullCost;
              bestFrontier = fr;
              bestPath = path;
            }
          }
        }
      }

      if (bestFrontier && bestPath) {
        robot.state = 'EXPLORING';
        robot.targetCell = bestFrontier;
        robot.path = bestPath;
        robot.pathIdx = 1;
        robot.taskLabel = `Explore (${bestFrontier.r},${bestFrontier.c})`;
      }
    }
  }

  _collectFrontiers() {
    const frontiers = [];
    for (let r = 1; r < GRID_SIZE - 1; r++) {
      for (let c = 1; c < GRID_SIZE - 1; c++) {
        if (this.sharedExplored[r][c] !== DISCOVERY_STATE.EXPLORED) continue;
        const kt = this.sharedKnownType[r][c];
        if (kt === CELL_TYPE.WALL || kt === CELL_TYPE.RUBBLE) continue;

        let touchesUnknown = false;
        for (const [dr, dc] of [[-1, 0], [1, 0], [0, -1], [0, 1]]) {
          if (this.sharedExplored[r + dr][c + dc] === DISCOVERY_STATE.UNKNOWN) {
            touchesUnknown = true;
            break;
          }
        }
        if (touchesUnknown) frontiers.push({ r, c });
      }
    }
    return frontiers;
  }

  _assignCharger(robot) {
    if (robot.assignedSurvivor) {
      robot.assignedSurvivor.assignedTo = null;
      robot.assignedSurvivor = null;
    }
    let bestCharger = null;
    let bestPath = null;
    for (const ch of this.world.chargers) {
      const path = astarPath({ r: robot.r, c: robot.c }, ch, this.sharedKnownType, this.sharedExplored);
      if (path.length > 0 && (!bestPath || path.length < bestPath.length)) {
        bestCharger = ch;
        bestPath = path;
      }
    }
    if (bestCharger && bestPath) {
      robot.state = 'TO_CHARGER';
      robot.targetCell = { r: bestCharger.r, c: bestCharger.c };
      robot.path = bestPath;
      robot.pathIdx = 1;
      robot.taskLabel = `Charge @ ${bestCharger.label}`;
      this._logEvent('WARN', `${robot.id} low battery (${robot.battery.toFixed(0)}%) -> routing to ${bestCharger.label}.`);
    }
  }

  _stepRobot(robot, dt) {
    if (robot.state === 'FAILED') return;

    if (robot.replanCooldown > 0) robot.replanCooldown -= dt;

    // Charging state
    if (robot.state === 'CHARGING') {
      robot.battery = Math.min(100, robot.battery + dt * 22);
      if (robot.battery >= BATTERY_FULL_THRESHOLD) {
        robot.state = 'IDLE';
        robot.taskLabel = 'Charged / Standby';
        this._logEvent('SUCCESS', `${robot.id} recharged (${robot.battery.toFixed(0)}%) -> returning to swarm.`);
        this.allocateTasks();
      }
      return;
    }

    // Rescue stabilization timer
    if (robot.rescueTimer > 0) {
      robot.rescueTimer -= dt;
      return;
    }

    // If no active path, check arrival actions
    if (!robot.path || robot.pathIdx >= robot.path.length) {
      if (robot.state === 'TO_SURVIVOR' && robot.assignedSurvivor) {
        const surv = robot.assignedSurvivor;
        robot.carryingSurvivor = surv;
        robot.assignedSurvivor = null;
        robot.rescueTimer = 0.55;
        // Route to nearest Rescue Zone
        let bestZone = this.world.rescueZones[0];
        let bestPath = null;
        for (const rz of this.world.rescueZones) {
          const p = astarPath({ r: robot.r, c: robot.c }, rz, this.sharedKnownType, this.sharedExplored);
          if (p.length > 0 && (!bestPath || p.length < bestPath.length)) {
            bestZone = rz;
            bestPath = p;
          }
        }
        robot.state = 'CARRYING';
        robot.targetCell = { r: bestZone.r, c: bestZone.c };
        robot.path = bestPath || [];
        robot.pathIdx = 1;
        robot.taskLabel = `Evac ${surv.id} -> ${bestZone.label}`;
        this._logEvent('TASK', `${robot.id} stabilized ${surv.id} -> evacuating to ${bestZone.label}.`);
        return;
      }

      if (robot.state === 'CARRYING' && robot.carryingSurvivor) {
        const surv = robot.carryingSurvivor;
        surv.rescued = true;
        surv.assignedTo = null;
        robot.carryingSurvivor = null;
        robot.state = 'IDLE';
        robot.targetCell = null;
        robot.taskLabel = 'Evacuation Complete';
        this._logEvent('SUCCESS', `${robot.id} rescued ${surv.id} safely!`);
        this._logComm(robot.id, 'SWARM', `RESCUED ${surv.id}`);
        this.allocateTasks();
        return;
      }

      if (robot.state === 'TO_CHARGER') {
        robot.state = 'CHARGING';
        robot.taskLabel = 'Inductive Charging';
        return;
      }

      robot.state = 'IDLE';
      robot.targetCell = null;
      return;
    }

    // Dynamic obstacle detection along next 2 path cells
    const nextCell = robot.path[robot.pathIdx];
    const lookCells = robot.path.slice(robot.pathIdx, robot.pathIdx + 2);
    const dynThreat = this.world.dynamicObstacles.find((obs) =>
      lookCells.some((lc) => Math.abs(obs.r - lc.r) + Math.abs(obs.c - lc.c) <= 1)
    );
    if (dynThreat && robot.replanCooldown <= 0) {
      const avoid = new Set([
        `${dynThreat.r},${dynThreat.c}`,
        `${dynThreat.r + dynThreat.dr},${dynThreat.c + dynThreat.dc}`,
      ]);
      if (robot.targetCell) {
        const alt = astarPath({ r: robot.r, c: robot.c }, robot.targetCell, this.sharedKnownType, this.sharedExplored, avoid);
        if (alt.length >= 2) {
          robot.path = alt;
          robot.pathIdx = 1;
          robot.replanCooldown = 0.65;
          this.avoidancesCount++;
          this._logEvent('WARN', `${robot.id} detected ${dynThreat.id} ahead -> dynamically rerouted.`);
          return;
        }
      }
      // Yield in place briefly if narrow choke
      robot.replanCooldown = 0.4;
      this.avoidancesCount++;
      return;
    }

    // Inter-robot collision avoidance (priority by robot index)
    const targetWorld = gridToWorld(nextCell.r, nextCell.c, 0);
    const myIdx = this.robots.indexOf(robot);
    const blockedByPeer = this.robots.some((other, oIdx) => {
      if (oIdx === myIdx || other.state === 'FAILED') return false;
      const distToNext = Math.hypot(other.worldX - targetWorld.x, other.worldZ - targetWorld.z);
      return distToNext < 1.35 && oIdx < myIdx;
    });
    if (blockedByPeer && robot.yieldTimer < 0.9) {
      robot.yieldTimer += dt;
      return;
    }
    robot.yieldTimer = 0;

    // Move smoothly toward targetWorld
    const dx = targetWorld.x - robot.worldX;
    const dz = targetWorld.z - robot.worldZ;
    const dist = Math.hypot(dx, dz);

    if (dist < 0.08) {
      robot.worldX = targetWorld.x;
      robot.worldZ = targetWorld.z;
      robot.r = nextCell.r;
      robot.c = nextCell.c;
      robot.pathIdx++;
      return;
    }

    // Smooth yaw orientation
    const desiredYaw = Math.atan2(dx, dz);
    let diff = desiredYaw - robot.yaw;
    while (diff > Math.PI) diff -= Math.PI * 2;
    while (diff < -Math.PI) diff += Math.PI * 2;
    robot.yaw += diff * Math.min(1, dt * 10);

    const stepDist = Math.min(dist, robot.speed * dt);
    robot.worldX += (dx / dist) * stepDist;
    robot.worldZ += (dz / dist) * stepDist;
    robot.distanceTraveled += stepDist;
    robot.battery = Math.max(2, robot.battery - stepDist * 0.28);

    const gpos = worldToGrid(robot.worldX, robot.worldZ);
    robot.r = gpos.r;
    robot.c = gpos.c;

    // Spin wheels proportionally to forward motion
    for (const wheel of robot.model.wheels) {
      wheel.rotation.x += stepDist * 4.5;
    }

    // Update carried survivor position right above robot if carrying
    if (robot.carryingSurvivor) {
      const s = robot.carryingSurvivor;
      s.r = robot.r;
      s.c = robot.c;
      s.mesh.visible = true;
      s.mesh.position.set(robot.worldX, 1.05, robot.worldZ);
      s.halo.visible = false;
    }
  }

  _updateRobotVisuals(robot, dt) {
    const h = this.world.terrainHeights[robot.r]?.[robot.c] || 0;
    robot.model.root.position.set(robot.worldX, h, robot.worldZ);
    robot.model.root.rotation.y = robot.yaw;

    // Rotating LiDAR turret
    if (robot.state !== 'FAILED') {
      robot.model.lidarGroup.rotation.y += dt * 4.8;
      robot.model.lidarGroup.visible = true;
    } else {
      robot.model.lidarGroup.visible = false;
    }

    // Dorsal 3D battery indicator
    const batFrac = Math.max(0.05, robot.battery / 100);
    robot.model.batFill.scale.x = batFrac;
    robot.model.batFill.position.x = -0.3 * (1 - batFrac);
    const batHex =
      robot.battery > 50 ? 0x00e676 : robot.battery > 25 ? 0xffb300 : 0xff3d71;
    robot.model.batFillMat.color.setHex(batHex);

    // Floating status badge
    const badgeCol = robot.state === 'FAILED' ? '#ff3d71' : robot.colorCss;
    const statusText =
      robot.state === 'FAILED'
        ? `${robot.id} FAILED`
        : `${robot.id} ${robot.state} ${robot.battery.toFixed(0)}%`;
    updateStatusSprite(robot.model.statusSprite, statusText, badgeCol);
  }

  failRobot(robotId = null) {
    const candidates = this.robots.filter((r) => r.state !== 'FAILED');
    if (candidates.length === 0) return null;

    // Prefer failing a robot currently holding a rescue or active task for dramatic reassignment
    let victim = robotId
      ? candidates.find((r) => r.id === robotId)
      : candidates.find((r) => r.assignedSurvivor || r.carryingSurvivor) || candidates[0];
    if (!victim) victim = candidates[0];

    const orphanedSurv = victim.assignedSurvivor || victim.carryingSurvivor;
    if (victim.carryingSurvivor) {
      victim.carryingSurvivor.r = victim.r;
      victim.carryingSurvivor.c = victim.c;
      const p = gridToWorld(victim.r, victim.c, 0.42);
      victim.carryingSurvivor.mesh.position.set(p.x, p.y, p.z);
      victim.carryingSurvivor.assignedTo = null;
      victim.carryingSurvivor = null;
    }
    if (victim.assignedSurvivor) {
      victim.assignedSurvivor.assignedTo = null;
      victim.assignedSurvivor = null;
    }

    victim.state = 'FAILED';
    victim.path = [];
    victim.targetCell = null;
    victim.taskLabel = 'OFFLINE (FAULT)';

    this._logEvent('FAULT', `${victim.id} experienced critical drive/telemetry failure!`);
    this._logComm('SWARM', 'ALL', `HEARTBEAT LOST: ${victim.id}`);

    if (orphanedSurv) {
      this.reassignmentsCount++;
      this._logEvent('REASSIGN', `Reclaiming ${orphanedSurv.id} from failed ${victim.id} -> reallocating swarm.`);
    } else {
      this.reassignmentsCount++;
      this._logEvent('REASSIGN', `Redistributing ${victim.id} sector coverage to healthy units.`);
    }

    this.allocateTasks();
    return victim;
  }

  recoverAllRobots() {
    let count = 0;
    for (const robot of this.robots) {
      if (robot.state === 'FAILED') {
        robot.state = 'IDLE';
        robot.battery = Math.max(robot.battery, 65);
        robot.taskLabel = 'Restored / Standby';
        count++;
      }
    }
    if (count > 0) {
      this._logEvent('SUCCESS', `Recovered ${count} offline robot(s) back to active swarm.`);
      this.allocateTasks();
    }
    return count;
  }

  getAnalytics() {
    const exploredPct = (this.exploredCount / this.totalCells) * 100;
    const rescuedCount = this.world.survivors.filter((s) => s.rescued).length;
    const detectedCount = this.world.survivors.filter((s) => s.detected).length;
    const totalSurvivors = this.world.survivors.length;
    const activeCount = this.robots.filter((r) => r.state !== 'FAILED').length;
    const avgBattery =
      this.robots.reduce((acc, r) => acc + r.battery, 0) / Math.max(1, this.robots.length);
    const totalDistance = this.robots.reduce((acc, r) => acc + r.distanceTraveled, 0);

    return {
      exploredPct,
      rescuedCount,
      detectedCount,
      totalSurvivors,
      activeCount,
      totalRobots: this.robots.length,
      avgBattery,
      totalDistance,
      commPackets: this.commPackets,
      reassignmentsCount: this.reassignmentsCount,
      avoidancesCount: this.avoidancesCount,
      elapsed: this.simElapsed,
    };
  }
}
