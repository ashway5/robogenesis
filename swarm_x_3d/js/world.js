/**
 * Lightweight 3D Disaster Rescue Environment (Three.js).
 * Uses merged/instanced low-poly meshes and zero real-time shadow maps
 * for smooth framerates on Intel integrated graphics.
 */
import * as THREE from 'three';
import { CELL_SIZE, CELL_TYPE, GRID_SIZE, HALF_WORLD, gridToWorld } from './config.js';

function createSeededRng(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

export class DisasterWorld {
  constructor(scene) {
    this.scene = scene;
    this.group = new THREE.Group();
    this.scene.add(this.group);

    this.grid = [];
    this.terrainHeights = [];
    this.survivors = [];
    this.chargers = [];
    this.rescueZones = [];
    this.dynamicObstacles = [];

    this._animatedMeshes = [];
    this._dynamicGroup = new THREE.Group();
    this.scene.add(this._dynamicGroup);
  }

  build(seed = 2026) {
    // Clear existing world objects cleanly
    while (this.group.children.length > 0) {
      this.group.remove(this.group.children[0]);
    }
    while (this._dynamicGroup.children.length > 0) {
      this._dynamicGroup.remove(this._dynamicGroup.children[0]);
    }

    this._animatedMeshes = [];
    this.survivors = [];
    this.chargers = [];
    this.rescueZones = [];
    this.dynamicObstacles = [];

    const rng = createSeededRng(seed);
    this._generateGridLayout(rng);
    this._buildTerrainFloor();
    this._buildStructuresAndRubble(rng);
    this._buildRescueAndChargingPads();
    this._spawnSurvivors();
    this._spawnInitialDynamicObstacles(rng);
  }

  _generateGridLayout(rng) {
    this.grid = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(CELL_TYPE.FREE));
    this.terrainHeights = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(0));

    // Perimeter containment walls
    for (let i = 0; i < GRID_SIZE; i++) {
      this.grid[0][i] = CELL_TYPE.WALL;
      this.grid[GRID_SIZE - 1][i] = CELL_TYPE.WALL;
      this.grid[i][0] = CELL_TYPE.WALL;
      this.grid[i][GRID_SIZE - 1] = CELL_TYPE.WALL;
    }

    // Subtle 3D elevation relief on non-wall floor tiles
    for (let r = 1; r < GRID_SIZE - 1; r++) {
      for (let c = 1; c < GRID_SIZE - 1; c++) {
        const wave = Math.sin(r * 0.42) * Math.cos(c * 0.38) * 0.08;
        this.terrainHeights[r][c] = Math.max(-0.06, Math.min(0.12, wave));
      }
    }

    // Structured collapsed building walls (clean lanes with multiple bypasses)
    const wallSegments = [
      [4, 8, 8, 8],
      [6, 13, 11, 13],
      [10, 4, 10, 9],
      [14, 7, 18, 7],
      [13, 15, 17, 15],
      [5, 17, 9, 17],
      [16, 11, 20, 11],
      [8, 19, 12, 19],
    ];
    for (const [r1, c1, r2, c2] of wallSegments) {
      for (let r = r1; r <= r2; r++) {
        for (let c = c1; c <= c2; c++) {
          this.grid[r][c] = CELL_TYPE.WALL;
        }
      }
    }

    // Scatter low-poly rubble piles while keeping robot spawn corner (1..6, 1..6) clear
    for (let r = 2; r < GRID_SIZE - 2; r++) {
      for (let c = 2; c < GRID_SIZE - 2; c++) {
        if (r <= 6 && c <= 6) continue;
        if (this.grid[r][c] !== CELL_TYPE.FREE) continue;
        if (rng() < 0.075) {
          this.grid[r][c] = CELL_TYPE.RUBBLE;
        }
      }
    }

    // Charging stations (clear safe pads)
    const chargerCoords = [
      { r: 2, c: 11, label: 'CHG-NORTH' },
      { r: 12, c: 2, label: 'CHG-WEST' },
      { r: 20, c: 20, label: 'CHG-EAST' },
    ];
    for (const ch of chargerCoords) {
      this._clearNeighborhood(ch.r, ch.c);
      this.grid[ch.r][ch.c] = CELL_TYPE.CHARGER;
      this.chargers.push(ch);
    }

    // Rescue triage zones
    const rescueCoords = [
      { r: 4, c: 20, label: 'ZONE-ALPHA' },
      { r: 14, c: 19, label: 'ZONE-BETA' },
      { r: 19, c: 4, label: 'ZONE-GAMMA' },
    ];
    for (const rz of rescueCoords) {
      this._clearNeighborhood(rz.r, rz.c);
      this.grid[rz.r][rz.c] = CELL_TYPE.RESCUE_ZONE;
      this.rescueZones.push(rz);
    }
  }

  _clearNeighborhood(r, c) {
    for (let dr = -1; dr <= 1; dr++) {
      for (let dc = -1; dc <= 1; dc++) {
        const nr = r + dr;
        const nc = c + dc;
        if (nr > 0 && nr < GRID_SIZE - 1 && nc > 0 && nc < GRID_SIZE - 1) {
          if (this.grid[nr][nc] === CELL_TYPE.WALL || this.grid[nr][nc] === CELL_TYPE.RUBBLE) {
            this.grid[nr][nc] = CELL_TYPE.FREE;
          }
        }
      }
    }
  }

  _buildTerrainFloor() {
    // Base plane under the whole disaster sector
    const baseGeo = new THREE.PlaneGeometry(GRID_SIZE * CELL_SIZE + 8, GRID_SIZE * CELL_SIZE + 8);
    const baseMat = new THREE.MeshLambertMaterial({ color: 0x060b16 });
    const baseMesh = new THREE.Mesh(baseGeo, baseMat);
    baseMesh.rotation.x = -Math.PI / 2;
    baseMesh.position.y = -0.15;
    this.group.add(baseMesh);

    // Subtle tactical grid helper
    const gridHelper = new THREE.GridHelper(GRID_SIZE * CELL_SIZE, GRID_SIZE, 0x1a3358, 0x10213b);
    gridHelper.position.y = 0.01;
    this.group.add(gridHelper);

    // Instanced terrain tiles for subtle 3D elevation variation
    const tileGeo = new THREE.BoxGeometry(CELL_SIZE * 0.96, 0.22, CELL_SIZE * 0.96);
    const tileMat = new THREE.MeshLambertMaterial({ color: 0x111d33 });
    const count = GRID_SIZE * GRID_SIZE;
    const inst = new THREE.InstancedMesh(tileGeo, tileMat, count);
    const dummy = new THREE.Object3D();
    let idx = 0;

    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const p = gridToWorld(r, c, -0.11 + this.terrainHeights[r][c]);
        dummy.position.set(p.x, p.y, p.z);
        dummy.updateMatrix();
        inst.setMatrixAt(idx++, dummy.matrix);
      }
    }
    inst.instanceMatrix.needsUpdate = true;
    this.group.add(inst);
  }

  _buildStructuresAndRubble(rng) {
    const wallGeo = new THREE.BoxGeometry(CELL_SIZE * 0.96, 1.85, CELL_SIZE * 0.96);
    const wallMat = new THREE.MeshLambertMaterial({ color: 0x1d2e4a });
    const trimGeo = new THREE.BoxGeometry(CELL_SIZE * 0.98, 0.14, CELL_SIZE * 0.98);
    const trimMat = new THREE.MeshBasicMaterial({ color: 0x2979ff });

    const rubbleGeo = new THREE.DodecahedronGeometry(0.45, 0);
    const rubbleMat = new THREE.MeshLambertMaterial({ color: 0x455269 });

    const wallPositions = [];
    const rubbleTransforms = [];

    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const t = this.grid[r][c];
        if (t === CELL_TYPE.WALL) {
          wallPositions.push({ r, c });
        } else if (t === CELL_TYPE.RUBBLE) {
          // 3 small low-poly rocks per rubble cell
          const p = gridToWorld(r, c, 0);
          for (let k = 0; k < 3; k++) {
            rubbleTransforms.push({
              x: p.x + (rng() - 0.5) * 0.8,
              y: 0.25 + rng() * 0.18,
              z: p.z + (rng() - 0.5) * 0.8,
              sx: 0.7 + rng() * 0.7,
              sy: 0.6 + rng() * 0.6,
              sz: 0.7 + rng() * 0.7,
              ry: rng() * Math.PI,
            });
          }
        }
      }
    }

    if (wallPositions.length > 0) {
      const wallInst = new THREE.InstancedMesh(wallGeo, wallMat, wallPositions.length);
      const trimInst = new THREE.InstancedMesh(trimGeo, trimMat, wallPositions.length);
      const dummy = new THREE.Object3D();
      wallPositions.forEach((wp, i) => {
        const p = gridToWorld(wp.r, wp.c, 0.92);
        dummy.position.set(p.x, p.y, p.z);
        dummy.scale.set(1, 1, 1);
        dummy.rotation.set(0, 0, 0);
        dummy.updateMatrix();
        wallInst.setMatrixAt(i, dummy.matrix);

        dummy.position.set(p.x, 1.88, p.z);
        dummy.updateMatrix();
        trimInst.setMatrixAt(i, dummy.matrix);
      });
      wallInst.instanceMatrix.needsUpdate = true;
      trimInst.instanceMatrix.needsUpdate = true;
      this.group.add(wallInst, trimInst);
    }

    if (rubbleTransforms.length > 0) {
      const rubInst = new THREE.InstancedMesh(rubbleGeo, rubbleMat, rubbleTransforms.length);
      const dummy = new THREE.Object3D();
      rubbleTransforms.forEach((rt, i) => {
        dummy.position.set(rt.x, rt.y, rt.z);
        dummy.scale.set(rt.sx, rt.sy, rt.sz);
        dummy.rotation.set(rt.ry * 0.5, rt.ry, 0);
        dummy.updateMatrix();
        rubInst.setMatrixAt(i, dummy.matrix);
      });
      rubInst.instanceMatrix.needsUpdate = true;
      this.group.add(rubInst);
    }
  }

  _buildRescueAndChargingPads() {
    const padGeo = new THREE.CylinderGeometry(0.82, 0.88, 0.12, 12);
    const ringGeo = new THREE.RingGeometry(0.68, 0.84, 16);

    for (const ch of this.chargers) {
      const p = gridToWorld(ch.r, ch.c, 0.08);
      const pad = new THREE.Mesh(padGeo, new THREE.MeshLambertMaterial({ color: 0x0b3a4a }));
      pad.position.set(p.x, p.y, p.z);
      this.group.add(pad);

      const ring = new THREE.Mesh(
        ringGeo,
        new THREE.MeshBasicMaterial({ color: 0x00e5ff, side: THREE.DoubleSide })
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(p.x, 0.16, p.z);
      this.group.add(ring);
      this._animatedMeshes.push({ mesh: ring, type: 'pulse', baseY: 0.16 });
    }

    for (const rz of this.rescueZones) {
      const p = gridToWorld(rz.r, rz.c, 0.08);
      const pad = new THREE.Mesh(padGeo, new THREE.MeshLambertMaterial({ color: 0x0e4429 }));
      pad.position.set(p.x, p.y, p.z);
      this.group.add(pad);

      const beacon = new THREE.Mesh(
        new THREE.OctahedronGeometry(0.28, 0),
        new THREE.MeshBasicMaterial({ color: 0x00e676, wireframe: true })
      );
      beacon.position.set(p.x, 0.9, p.z);
      this.group.add(beacon);
      this._animatedMeshes.push({ mesh: beacon, type: 'spin', baseY: 0.9 });
    }
  }

  _spawnSurvivors() {
    const survivorSpots = [
      { id: 'SURV-01', r: 3, c: 15 },
      { id: 'SURV-02', r: 8, c: 21 },
      { id: 'SURV-03', r: 15, c: 10 },
      { id: 'SURV-04', r: 20, c: 15 },
      { id: 'SURV-05', r: 16, c: 3 },
      { id: 'SURV-06', r: 11, c: 16 },
    ];

    const podGeo = new THREE.CylinderGeometry(0.26, 0.34, 0.72, 8);
    const haloGeo = new THREE.RingGeometry(0.45, 0.62, 16);

    survivorSpots.forEach((spot, idx) => {
      this._clearNeighborhood(spot.r, spot.c);
      this.grid[spot.r][spot.c] = CELL_TYPE.FREE;
      const p = gridToWorld(spot.r, spot.c, 0.42);

      const podMat = new THREE.MeshBasicMaterial({ color: 0xffb300 });
      const pod = new THREE.Mesh(podGeo, podMat);
      pod.position.set(p.x, p.y, p.z);

      const halo = new THREE.Mesh(
        haloGeo,
        new THREE.MeshBasicMaterial({ color: 0xffb300, side: THREE.DoubleSide })
      );
      halo.rotation.x = -Math.PI / 2;
      halo.position.set(p.x, 0.08, p.z);

      this.group.add(pod, halo);
      this.survivors.push({
        id: spot.id,
        r: spot.r,
        c: spot.c,
        detected: false,
        rescued: false,
        assignedTo: null,
        mesh: pod,
        halo,
        phase: idx * 1.1,
      });
    });
  }

  _spawnInitialDynamicObstacles(rng) {
    const candidates = [
      { r: 7, c: 5, dr: 0, dc: 1 },
      { r: 12, c: 12, dr: 1, dc: 0 },
      { r: 18, c: 9, dr: 0, dc: -1 },
    ];
    for (const cand of candidates) {
      this.addDynamicObstacle(cand.r, cand.c, cand.dr, cand.dc);
    }
  }

  addDynamicObstacle(r = null, c = null, dr = null, dc = null) {
    if (r === null || c === null) {
      for (let attempt = 0; attempt < 60; attempt++) {
        const rr = 3 + Math.floor(Math.random() * (GRID_SIZE - 6));
        const cc = 3 + Math.floor(Math.random() * (GRID_SIZE - 6));
        if (this.grid[rr][cc] === CELL_TYPE.FREE && !(rr <= 6 && cc <= 6)) {
          r = rr;
          c = cc;
          break;
        }
      }
      if (r === null) return null;
    }

    if (this.grid[r][c] !== CELL_TYPE.FREE) {
      this.grid[r][c] = CELL_TYPE.FREE;
    }
    const dirs = [
      [0, 1],
      [1, 0],
      [0, -1],
      [-1, 0],
    ];
    if (dr === null || dc === null) {
      const pick = dirs[Math.floor(Math.random() * dirs.length)];
      dr = pick[0];
      dc = pick[1];
    }

    const geo = new THREE.OctahedronGeometry(0.56, 0);
    const mat = new THREE.MeshBasicMaterial({ color: 0xff3d71 });
    const mesh = new THREE.Mesh(geo, mat);
    const p = gridToWorld(r, c, 0.58);
    mesh.position.set(p.x, p.y, p.z);
    this._dynamicGroup.add(mesh);

    const obs = {
      id: `DYN-${this.dynamicObstacles.length + 1}`,
      r,
      c,
      dr,
      dc,
      worldX: p.x,
      worldZ: p.z,
      mesh,
      stepTimer: 0,
    };
    this.dynamicObstacles.push(obs);
    return obs;
  }

  isWalkable(r, c) {
    if (r < 0 || r >= GRID_SIZE || c < 0 || c >= GRID_SIZE) return false;
    const t = this.grid[r][c];
    return t !== CELL_TYPE.WALL && t !== CELL_TYPE.RUBBLE;
  }

  stepDynamicObstacles(dt) {
    for (const obs of this.dynamicObstacles) {
      obs.stepTimer += dt;
      obs.mesh.rotation.y += dt * 2.2;
      if (obs.stepTimer >= 0.7) {
        obs.stepTimer = 0;
        const nr = obs.r + obs.dr;
        const nc = obs.c + obs.dc;
        if (this.isWalkable(nr, nc)) {
          obs.r = nr;
          obs.c = nc;
        } else {
          // Reverse or pick open direction
          const revR = obs.r - obs.dr;
          const revC = obs.c - obs.dc;
          if (this.isWalkable(revR, revC)) {
            obs.dr = -obs.dr;
            obs.dc = -obs.dc;
            obs.r = revR;
            obs.c = revC;
          } else {
            for (const [tr, tc] of [[0, 1], [1, 0], [0, -1], [-1, 0]]) {
              if (this.isWalkable(obs.r + tr, obs.c + tc)) {
                obs.dr = tr;
                obs.dc = tc;
                obs.r += tr;
                obs.c += tc;
                break;
              }
            }
          }
        }
      }
      const target = gridToWorld(obs.r, obs.c, 0.58);
      obs.worldX += (target.x - obs.worldX) * Math.min(1, dt * 8);
      obs.worldZ += (target.z - obs.worldZ) * Math.min(1, dt * 8);
      obs.mesh.position.set(obs.worldX, 0.58, obs.worldZ);
    }
  }

  animate(elapsed, dt) {
    for (const item of this._animatedMeshes) {
      if (item.type === 'spin') {
        item.mesh.rotation.y += dt * 1.8;
        item.mesh.position.y = item.baseY + Math.sin(elapsed * 2.5) * 0.12;
      } else if (item.type === 'pulse') {
        const s = 0.92 + Math.sin(elapsed * 3.2) * 0.08;
        item.mesh.scale.set(s, s, 1);
      }
    }

    for (const surv of this.survivors) {
      if (surv.rescued) {
        surv.mesh.visible = false;
        surv.halo.visible = false;
        continue;
      }
      surv.mesh.visible = true;
      surv.halo.visible = true;
      const col = surv.detected ? 0x00e676 : 0xffb300;
      surv.mesh.material.color.setHex(col);
      surv.halo.material.color.setHex(col);
      surv.mesh.position.y = 0.44 + Math.sin(elapsed * 3.0 + surv.phase) * 0.1;
      const s = 0.85 + Math.sin(elapsed * 4.0 + surv.phase) * 0.18;
      surv.halo.scale.set(s, s, 1);
    }
  }
}
