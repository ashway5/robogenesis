/**
 * 3D Indoor Floorplan Environment (Commercial Floor-Care Presets).
 * Lightweight instanced geometry optimized for integrated graphics.
 */
import * as THREE from 'three';
import { CELL_SIZE, GRID_SIZE, HALF_WORLD, TRUTH_TYPE, gridToWorld } from './config.js';

function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class FloorplanWorld {
  constructor(scene) {
    this.scene = scene;
    this.group = new THREE.Group();
    this.dynGroup = new THREE.Group();
    this.scene.add(this.group, this.dynGroup);

    this.truthGrid = [];
    this.dockCell = { r: 2, c: 2 };
    this.goalCell = { r: GRID_SIZE - 3, c: GRID_SIZE - 3 };
    this.hasGoal = false;
    this.presetName = 'apartment';
    this.seed = 42;
    this.braidPct = 0.24;
    this.rng = mulberry32(42);
    this.dynamicObstacles = [];
    this.furnitureBoxes = [];
    this.totalCleanableCells = 0;
  }

  build(preset = 'apartment', options = {}) {
    this.presetName = preset;
    if (options.seed !== undefined) this.seed = Number(options.seed) || 42;
    if (options.braidPct !== undefined) this.braidPct = Number(options.braidPct);
    this.rng = mulberry32(this.seed);
    while (this.group.children.length > 0) this.group.remove(this.group.children[0]);
    while (this.dynGroup.children.length > 0) this.dynGroup.remove(this.dynGroup.children[0]);
    this.dynamicObstacles = [];
    this.furnitureBoxes = [];
    this.hasGoal = false;

    this.truthGrid = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(TRUTH_TYPE.FREE));

    // Perimeter walls
    for (let i = 0; i < GRID_SIZE; i++) {
      this.truthGrid[0][i] = TRUTH_TYPE.WALL;
      this.truthGrid[GRID_SIZE - 1][i] = TRUTH_TYPE.WALL;
      this.truthGrid[i][0] = TRUTH_TYPE.WALL;
      this.truthGrid[i][GRID_SIZE - 1] = TRUTH_TYPE.WALL;
    }

    if (preset === 'apartment') {
      this._layoutApartment();
    } else if (preset === 'studio') {
      this._layoutStudio();
    } else if (preset === 'office') {
      this._layoutOffice();
    } else if (preset === 'maze_braided') {
      this._layoutBraidedMaze();
    } else if (preset === 'maze_spiral') {
      this._layoutSpiralMaze();
    } else {
      this._layoutCustomBlank();
    }

    this.truthGrid[this.dockCell.r][this.dockCell.c] = TRUTH_TYPE.DOCK;
    if (this.hasGoal) {
      this.truthGrid[this.goalCell.r][this.goalCell.c] = TRUTH_TYPE.GOAL;
    }
    this._countCleanable();
    this._buildMeshes();
  }

  loadCustomMaze(grid, start = null, goal = null) {
    this.presetName = 'maze_custom';
    while (this.dynGroup.children.length > 0) this.dynGroup.remove(this.dynGroup.children[0]);
    this.dynamicObstacles = [];
    this.furnitureBoxes = [];

    this.truthGrid = Array.from({ length: GRID_SIZE }, (_, r) =>
      Array.from({ length: GRID_SIZE }, (_, c) => {
        if (r === 0 || r === GRID_SIZE - 1 || c === 0 || c === GRID_SIZE - 1) return TRUTH_TYPE.WALL;
        return grid[r]?.[c] ?? TRUTH_TYPE.FREE;
      })
    );
    this.dockCell = start ? { ...start } : { r: 1, c: 1 };
    this.goalCell = goal ? { ...goal } : { r: GRID_SIZE - 2, c: GRID_SIZE - 2 };
    this.hasGoal = true;
    this.truthGrid[this.dockCell.r][this.dockCell.c] = TRUTH_TYPE.DOCK;
    this.truthGrid[this.goalCell.r][this.goalCell.c] = TRUTH_TYPE.GOAL;
    this.rebuildMeshesOnly();
  }

  setCellTruth(r, c, truthType) {
    if (r <= 0 || r >= GRID_SIZE - 1 || c <= 0 || c >= GRID_SIZE - 1) return false;
    if (truthType === TRUTH_TYPE.DOCK) {
      if (this.truthGrid[this.dockCell.r][this.dockCell.c] === TRUTH_TYPE.DOCK) {
        this.truthGrid[this.dockCell.r][this.dockCell.c] = TRUTH_TYPE.FREE;
      }
      this.dockCell = { r, c };
      this.truthGrid[r][c] = TRUTH_TYPE.DOCK;
    } else if (truthType === TRUTH_TYPE.GOAL) {
      if (this.hasGoal && this.truthGrid[this.goalCell.r][this.goalCell.c] === TRUTH_TYPE.GOAL) {
        this.truthGrid[this.goalCell.r][this.goalCell.c] = TRUTH_TYPE.FREE;
      }
      this.goalCell = { r, c };
      this.hasGoal = true;
      this.truthGrid[r][c] = TRUTH_TYPE.GOAL;
    } else {
      if (r === this.dockCell.r && c === this.dockCell.c) return false;
      if (this.hasGoal && r === this.goalCell.r && c === this.goalCell.c) return false;
      this.truthGrid[r][c] = truthType;
    }
    this.rebuildMeshesOnly();
    return true;
  }

  rebuildMeshesOnly() {
    while (this.group.children.length > 0) this.group.remove(this.group.children[0]);
    this._countCleanable();
    this._buildMeshes();
  }

  _fillRect(r1, c1, r2, c2, type) {
    for (let r = r1; r <= r2; r++) {
      for (let c = c1; c <= c2; c++) {
        if (r > 0 && r < GRID_SIZE - 1 && c > 0 && c < GRID_SIZE - 1) {
          this.truthGrid[r][c] = type;
        }
      }
    }
  }

  _layoutApartment() {
    this.dockCell = { r: 2, c: 2 };
    // Interior partition walls with wide doorways
    this._fillRect(1, 14, 10, 14, TRUTH_TYPE.WALL);   // Living / Bedroom divider
    this._fillRect(6, 14, 8, 14, TRUTH_TYPE.FREE);    // Doorway
    this._fillRect(15, 1, 15, 19, TRUTH_TYPE.WALL);   // South Kitchen/Hall divider
    this._fillRect(15, 6, 15, 8, TRUTH_TYPE.FREE);    // Hallway door
    this._fillRect(15, 15, 15, 17, TRUTH_TYPE.FREE);  // Kitchen pass

    // Living Room Sofa & Coffee Table
    this._addFurniture(4, 5, 5, 9, 0.55, 0x334155);
    this._addFurniture(8, 6, 9, 8, 0.35, 0x475569);
    // Living Room Carpet Rug
    this._fillRect(6, 4, 12, 11, TRUTH_TYPE.CARPET);
    this._addFurniture(8, 6, 9, 8, 0.35, 0x475569); // Keep coffee table over carpet

    // Bedroom Bed & Nightstand
    this._addFurniture(3, 19, 7, 24, 0.45, 0x3b495e);
    this._addFurniture(11, 22, 13, 25, 0.6, 0x475569);
    this._fillRect(9, 17, 13, 21, TRUTH_TYPE.CARPET);

    // Kitchen Island & Dining Table
    this._addFurniture(19, 17, 21, 22, 0.72, 0x3b495e);
    this._addFurniture(19, 4, 22, 8, 0.62, 0x475569);
  }

  _layoutStudio() {
    this.dockCell = { r: 2, c: 2 };
    this._fillRect(1, 18, 8, 18, TRUTH_TYPE.WALL);
    this._fillRect(5, 18, 7, 18, TRUTH_TYPE.FREE);

    this._fillRect(7, 6, 14, 13, TRUTH_TYPE.CARPET);
    this._addFurniture(8, 7, 9, 12, 0.52, 0x334155);
    this._addFurniture(11, 8, 12, 11, 0.32, 0x475569);
    this._addFurniture(19, 5, 21, 11, 0.7, 0x3b495e);
    this._addFurniture(18, 19, 22, 23, 0.48, 0x334155);
  }

  _layoutOffice() {
    this.dockCell = { r: 2, c: 2 };
    this._fillRect(1, 13, 11, 13, TRUTH_TYPE.WALL);
    this._fillRect(5, 13, 7, 13, TRUTH_TYPE.FREE);
    this._fillRect(14, 13, 26, 13, TRUTH_TYPE.WALL);
    this._fillRect(19, 13, 21, 13, TRUTH_TYPE.FREE);

    // Conference Room
    this._fillRect(5, 16, 12, 24, TRUTH_TYPE.CARPET);
    this._addFurniture(7, 18, 10, 22, 0.62, 0x3b495e);
    // Workstations
    this._addFurniture(6, 4, 8, 8, 0.62, 0x475569);
    this._addFurniture(17, 4, 19, 9, 0.62, 0x475569);
    this._addFurniture(18, 17, 21, 22, 0.62, 0x475569);
  }

  _layoutBraidedMaze() {
    // Fill interior with walls, then carve complex recursive-backtracker corridors
    for (let r = 1; r < GRID_SIZE - 1; r++) {
      for (let c = 1; c < GRID_SIZE - 1; c++) {
        this.truthGrid[r][c] = TRUTH_TYPE.WALL;
      }
    }

    const startR = 1;
    const startC = 1;
    this.truthGrid[startR][startC] = TRUTH_TYPE.FREE;
    const stack = [[startR, startC]];
    const dirs = [[0, 2], [2, 0], [0, -2], [-2, 0]];

    while (stack.length > 0) {
      const [cr, cc] = stack[stack.length - 1];
      const shuffled = [...dirs].sort(() => this.rng() - 0.5);
      let carved = false;
      for (const [dr, dc] of shuffled) {
        const nr = cr + dr;
        const nc = cc + dc;
        if (nr >= 1 && nr < GRID_SIZE - 1 && nc >= 1 && nc < GRID_SIZE - 1 && this.truthGrid[nr][nc] === TRUTH_TYPE.WALL) {
          this.truthGrid[cr + dr / 2][cc + dc / 2] = TRUTH_TYPE.FREE;
          this.truthGrid[nr][nc] = TRUTH_TYPE.FREE;
          stack.push([nr, nc]);
          carved = true;
          break;
        }
      }
      if (!carved) stack.pop();
    }

    // Braid ~20% of dead-ends to create deceptive loops & multi-path choices
    for (let r = 1; r < GRID_SIZE - 1; r += 2) {
      for (let c = 1; c < GRID_SIZE - 1; c += 2) {
        if (this.truthGrid[r][c] !== TRUTH_TYPE.FREE) continue;
        const wallNeighbors = [];
        for (const [dr, dc] of [[0, 1], [1, 0], [0, -1], [-1, 0]]) {
          const wr = r + dr;
          const wc = c + dc;
          const nr = r + dr * 2;
          const nc = c + dc * 2;
          if (nr >= 1 && nr < GRID_SIZE - 1 && nc >= 1 && nc < GRID_SIZE - 1 && this.truthGrid[wr][wc] === TRUTH_TYPE.WALL) {
            wallNeighbors.push([wr, wc]);
          }
        }
        if (wallNeighbors.length >= 3 && this.rng() < this.braidPct) {
          const [wr, wc] = wallNeighbors[Math.floor(this.rng() * wallNeighbors.length)];
          this.truthGrid[wr][wc] = TRUTH_TYPE.FREE;
        }
      }
    }

    // Add carpet/high-resistance patches in mid-maze corridors
    for (let r = 5; r < GRID_SIZE - 5; r++) {
      for (let c = 5; c < GRID_SIZE - 5; c++) {
        if (this.truthGrid[r][c] === TRUTH_TYPE.FREE && ((r >= 9 && r <= 12 && c >= 9 && c <= 14) || (r >= 17 && r <= 20 && c >= 15 && c <= 20))) {
          this.truthGrid[r][c] = TRUTH_TYPE.CARPET;
        }
      }
    }

    this.dockCell = { r: 1, c: 1 };
    // Pick bottom-right reachable odd cell for Goal
    let gr = GRID_SIZE - 3;
    let gc = GRID_SIZE - 3;
    if (this.truthGrid[gr][gc] === TRUTH_TYPE.WALL) {
      for (let r = GRID_SIZE - 2; r >= 1; r--) {
        for (let c = GRID_SIZE - 2; c >= 1; c--) {
          if (this.truthGrid[r][c] === TRUTH_TYPE.FREE) {
            gr = r;
            gc = c;
            break;
          }
        }
        if (this.truthGrid[gr][gc] === TRUTH_TYPE.FREE) break;
      }
    }
    this.goalCell = { r: gr, c: gc };
    this.hasGoal = true;
    this.spawnDynamicObstacle();
  }

  _layoutSpiralMaze() {
    // Nested concentric rings with staggered gates & decoy alcoves
    const rings = [];
    for (let m = 3; m < Math.floor(GRID_SIZE / 2) - 1; m += 3) rings.push(m);
    for (let idx = 0; idx < rings.length; idx++) {
      const m = rings[idx];
      const max = GRID_SIZE - 1 - m;
      for (let i = m; i <= max; i++) {
        this.truthGrid[m][i] = TRUTH_TYPE.WALL;
        this.truthGrid[max][i] = TRUTH_TYPE.WALL;
        this.truthGrid[i][m] = TRUTH_TYPE.WALL;
        this.truthGrid[i][max] = TRUTH_TYPE.WALL;
      }
      // Staggered main gate + decoy dead-end baffles
      if (idx % 2 === 0) {
        this.truthGrid[max][Math.floor((m + max) / 2)] = TRUTH_TYPE.FREE;
        this.truthGrid[m][Math.min(max - 1, m + 2)] = TRUTH_TYPE.FREE;
      } else {
        this.truthGrid[m][Math.floor((m + max) / 2)] = TRUTH_TYPE.FREE;
        this.truthGrid[Math.floor((m + max) / 2)][max] = TRUTH_TYPE.FREE;
      }
    }
    // Decoy radial baffles
    this._fillRect(1, 10, 2, 10, TRUTH_TYPE.WALL);
    this._fillRect(GRID_SIZE - 10, GRID_SIZE - 3, GRID_SIZE - 10, GRID_SIZE - 2, TRUTH_TYPE.WALL);
    this._fillRect(10, 4, 15, 4, TRUTH_TYPE.WALL);
    const mid = Math.floor(GRID_SIZE / 2);
    this._fillRect(mid - 3, mid - 3, mid + 2, mid + 2, TRUTH_TYPE.CARPET);

    this.dockCell = { r: 1, c: 1 };
    this.goalCell = { r: mid, c: mid };
    this.hasGoal = true;
  }

  _layoutCustomBlank() {
    this.dockCell = { r: 2, c: 2 };
    this.goalCell = { r: GRID_SIZE - 3, c: GRID_SIZE - 3 };
    this.hasGoal = true;
  }

  _addFurniture(r1, c1, r2, c2, height, color) {
    this._fillRect(r1, c1, r2, c2, TRUTH_TYPE.FURNITURE);
    this.furnitureBoxes.push({ r1, c1, r2, c2, height, color });
  }

  _countCleanable() {
    let n = 0;
    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const t = this.truthGrid[r][c];
        if (t === TRUTH_TYPE.FREE || t === TRUTH_TYPE.CARPET || t === TRUTH_TYPE.DOCK || t === TRUTH_TYPE.GOAL) n++;
      }
    }
    this.totalCleanableCells = n;
  }

  _buildMeshes() {
    const sizeWorld = GRID_SIZE * CELL_SIZE;

    // Clean architectural hardwood/slate floor
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(sizeWorld, sizeWorld),
      new THREE.MeshLambertMaterial({ color: 0x161d27 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = 0;
    this.group.add(floor);

    const gridHelper = new THREE.GridHelper(sizeWorld, GRID_SIZE, 0x263244, 0x1c2533);
    gridHelper.position.y = 0.005;
    this.group.add(gridHelper);

    // Carpet tiles (instanced subtle woven slate-indigo)
    const carpetCells = [];
    const wallCells = [];
    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        if (this.truthGrid[r][c] === TRUTH_TYPE.CARPET) carpetCells.push({ r, c });
        if (this.truthGrid[r][c] === TRUTH_TYPE.WALL) wallCells.push({ r, c });
      }
    }

    if (carpetCells.length > 0) {
      const cGeo = new THREE.PlaneGeometry(CELL_SIZE * 0.98, CELL_SIZE * 0.98);
      cGeo.rotateX(-Math.PI / 2);
      const cInst = new THREE.InstancedMesh(
        cGeo,
        new THREE.MeshLambertMaterial({ color: 0x232d42 }),
        carpetCells.length
      );
      const dummy = new THREE.Object3D();
      carpetCells.forEach((cell, i) => {
        const p = gridToWorld(cell.r, cell.c, 0.012);
        dummy.position.set(p.x, p.y, p.z);
        dummy.updateMatrix();
        cInst.setMatrixAt(i, dummy.matrix);
      });
      cInst.instanceMatrix.needsUpdate = true;
      this.group.add(cInst);
    }

    // Architectural walls (instanced)
    if (wallCells.length > 0) {
      const wGeo = new THREE.BoxGeometry(CELL_SIZE, 1.05, CELL_SIZE);
      const wInst = new THREE.InstancedMesh(
        wGeo,
        new THREE.MeshLambertMaterial({ color: 0x273242 }),
        wallCells.length
      );
      const capGeo = new THREE.BoxGeometry(CELL_SIZE * 1.01, 0.05, CELL_SIZE * 1.01);
      const capInst = new THREE.InstancedMesh(
        capGeo,
        new THREE.MeshBasicMaterial({ color: 0x3a4b63 }),
        wallCells.length
      );
      const dummy = new THREE.Object3D();
      wallCells.forEach((cell, i) => {
        const p = gridToWorld(cell.r, cell.c, 0.525);
        dummy.position.set(p.x, p.y, p.z);
        dummy.updateMatrix();
        wInst.setMatrixAt(i, dummy.matrix);

        dummy.position.set(p.x, 1.06, p.z);
        dummy.updateMatrix();
        capInst.setMatrixAt(i, dummy.matrix);
      });
      wInst.instanceMatrix.needsUpdate = true;
      capInst.instanceMatrix.needsUpdate = true;
      this.group.add(wInst, capInst);
    }

    // Furniture volumes
    for (const f of this.furnitureBoxes) {
      const rows = f.r2 - f.r1 + 1;
      const cols = f.c2 - f.c1 + 1;
      const geo = new THREE.BoxGeometry(cols * CELL_SIZE * 0.92, f.height, rows * CELL_SIZE * 0.92);
      const mat = new THREE.MeshLambertMaterial({ color: f.color });
      const mesh = new THREE.Mesh(geo, mat);
      const p1 = gridToWorld(f.r1, f.c1, 0);
      const p2 = gridToWorld(f.r2, f.c2, 0);
      mesh.position.set((p1.x + p2.x) / 2, f.height / 2, (p1.z + p2.z) / 2);
      this.group.add(mesh);
    }

    // Charging Dock Station
    const dp = gridToWorld(this.dockCell.r, this.dockCell.c, 0);
    const dockBase = new THREE.Mesh(
      new THREE.BoxGeometry(CELL_SIZE * 0.85, 0.06, CELL_SIZE * 0.7),
      new THREE.MeshLambertMaterial({ color: 0x1f2937 })
    );
    dockBase.position.set(dp.x, 0.03, dp.z);
    const dockTower = new THREE.Mesh(
      new THREE.BoxGeometry(CELL_SIZE * 0.72, 0.34, 0.14),
      new THREE.MeshLambertMaterial({ color: 0x0f172a })
    );
    dockTower.position.set(dp.x, 0.19, dp.z - CELL_SIZE * 0.32);
    const dockLed = new THREE.Mesh(
      new THREE.BoxGeometry(0.24, 0.05, 0.04),
      new THREE.MeshBasicMaterial({ color: 0x22c55e })
    );
    dockLed.position.set(dp.x, 0.28, dp.z - CELL_SIZE * 0.24);
    this.group.add(dockBase, dockTower, dockLed);

    // Maze Goal Beacon (if active)
    if (this.hasGoal) {
      const gp = gridToWorld(this.goalCell.r, this.goalCell.c, 0);
      const goalPad = new THREE.Mesh(
        new THREE.CylinderGeometry(CELL_SIZE * 0.38, CELL_SIZE * 0.42, 0.06, 20),
        new THREE.MeshBasicMaterial({ color: 0xa855f7 })
      );
      goalPad.position.set(gp.x, 0.03, gp.z);
      const goalBeam = new THREE.Mesh(
        new THREE.CylinderGeometry(0.08, 0.14, 0.95, 16),
        new THREE.MeshBasicMaterial({ color: 0xc084fc, transparent: true, opacity: 0.72 })
      );
      goalBeam.position.set(gp.x, 0.5, gp.z);
      const goalRing = new THREE.Mesh(
        new THREE.TorusGeometry(CELL_SIZE * 0.34, 0.03, 8, 24),
        new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
      );
      goalRing.rotation.x = Math.PI / 2;
      goalRing.position.set(gp.x, 0.12, gp.z);
      this.group.add(goalPad, goalBeam, goalRing);
    }
  }

  isPassableTruth(r, c) {
    if (r < 0 || r >= GRID_SIZE || c < 0 || c >= GRID_SIZE) return false;
    const t = this.truthGrid[r][c];
    return t !== TRUTH_TYPE.WALL && t !== TRUTH_TYPE.FURNITURE;
  }

  spawnDynamicObstacle(r = null, c = null) {
    if (r === null || c === null) {
      for (let attempt = 0; attempt < 60; attempt++) {
        const rr = 3 + Math.floor(Math.random() * (GRID_SIZE - 6));
        const cc = 3 + Math.floor(Math.random() * (GRID_SIZE - 6));
        if (this.isPassableTruth(rr, cc) && !(rr === this.dockCell.r && cc === this.dockCell.c)) {
          r = rr;
          c = cc;
          break;
        }
      }
      if (r === null) return null;
    }

    const p = gridToWorld(r, c, 0.35);
    const mesh = new THREE.Mesh(
      new THREE.CylinderGeometry(0.18, 0.22, 0.65, 12),
      new THREE.MeshLambertMaterial({ color: 0xf59e0b })
    );
    mesh.position.set(p.x, 0.35, p.z);
    this.dynGroup.add(mesh);

    const obs = {
      id: `OBS-${this.dynamicObstacles.length + 1}`,
      r,
      c,
      dr: 0,
      dc: 1,
      worldX: p.x,
      worldZ: p.z,
      mesh,
      timer: 0,
    };
    this.dynamicObstacles.push(obs);
    return obs;
  }

  stepDynamicObstacles(dt) {
    for (const obs of this.dynamicObstacles) {
      obs.timer += dt;
      if (obs.timer >= 0.85) {
        obs.timer = 0;
        const nr = obs.r + obs.dr;
        const nc = obs.c + obs.dc;
        if (this.isPassableTruth(nr, nc)) {
          obs.r = nr;
          obs.c = nc;
        } else {
          obs.dr = -obs.dr;
          obs.dc = -obs.dc;
          if (!this.isPassableTruth(obs.r + obs.dr, obs.c + obs.dc)) {
            for (const [tr, tc] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
              if (this.isPassableTruth(obs.r + tr, obs.c + tc)) {
                obs.dr = tr;
                obs.dc = tc;
                obs.r += tr;
                obs.c += tc;
                break;
              }
            }
          } else {
            obs.r += obs.dr;
            obs.c += obs.dc;
          }
        }
      }
      const tp = gridToWorld(obs.r, obs.c, 0.35);
      obs.worldX += (tp.x - obs.worldX) * Math.min(1, dt * 6);
      obs.worldZ += (tp.z - obs.worldZ) * Math.min(1, dt * 6);
      obs.mesh.position.set(obs.worldX, 0.35, obs.worldZ);
    }
  }
}
