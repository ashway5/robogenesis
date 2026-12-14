/**
 * 3D Swarm Visualization Overlays:
 * - Elevated navigation paths above terrain
 * - Exploration coverage overlay (InstancedMesh)
 * - Communication link beams between active robots
 * - Toggleable sensor detection rings
 */
import * as THREE from 'three';
import { CELL_SIZE, COMM_RANGE_WORLD, DISCOVERY_STATE, GRID_SIZE, gridToWorld } from './config.js';

export class SwarmVisualizer {
  constructor(scene, swarm) {
    this.scene = scene;
    this.swarm = swarm;

    this.layers = {
      paths: true,
      coverage: true,
      sensorRadius: true,
      commLinks: true,
    };

    // 1. Navigation paths (one reusable BufferGeometry line per robot)
    this.pathGroup = new THREE.Group();
    this.scene.add(this.pathGroup);
    this.pathLines = new Map();

    // 2. Exploration coverage InstancedMesh
    const covGeo = new THREE.PlaneGeometry(CELL_SIZE * 0.9, CELL_SIZE * 0.9);
    covGeo.rotateX(-Math.PI / 2);
    const covMat = new THREE.MeshBasicMaterial({
      color: 0x00e5ff,
      transparent: true,
      opacity: 0.13,
      depthWrite: false,
    });
    this.coverageInst = new THREE.InstancedMesh(covGeo, covMat, GRID_SIZE * GRID_SIZE);
    this.coverageInst.count = 0;
    this.scene.add(this.coverageInst);

    // 3. Communication link LineSegments (max 10 pairs for 5 robots)
    const maxPairs = 10;
    const commPos = new Float32Array(maxPairs * 2 * 3);
    const commGeo = new THREE.BufferGeometry();
    commGeo.setAttribute('position', new THREE.BufferAttribute(commPos, 3));
    const commMat = new THREE.LineBasicMaterial({
      color: 0x00e5ff,
      transparent: true,
      opacity: 0.52,
    });
    this.commLines = new THREE.LineSegments(commGeo, commMat);
    this.commLines.frustumCulled = false;
    this.scene.add(this.commLines);
  }

  setLayer(name, visible) {
    this.layers[name] = visible;
    if (name === 'paths') this.pathGroup.visible = visible;
    if (name === 'coverage') this.coverageInst.visible = visible;
    if (name === 'commLinks') this.commLines.visible = visible;
    if (name === 'sensorRadius') {
      for (const r of this.swarm.robots) {
        r.model.detectRing.visible = visible && r.state !== 'FAILED';
      }
    }
  }

  update(elapsed) {
    this._updatePaths();
    this._updateCoverage();
    this._updateCommLinks(elapsed);

    for (const r of this.swarm.robots) {
      r.model.detectRing.visible = this.layers.sensorRadius && r.state !== 'FAILED';
    }
  }

  _updatePaths() {
    if (!this.layers.paths) return;

    for (const robot of this.swarm.robots) {
      let line = this.pathLines.get(robot.id);
      if (!line) {
        const geo = new THREE.BufferGeometry();
        const mat = new THREE.LineBasicMaterial({
          color: robot.colorHex,
          transparent: true,
          opacity: 0.88,
        });
        line = new THREE.Line(geo, mat);
        this.pathGroup.add(line);
        this.pathLines.set(robot.id, line);
      }

      if (robot.state === 'FAILED' || !robot.path || robot.pathIdx >= robot.path.length) {
        line.visible = false;
        continue;
      }

      const pts = [new THREE.Vector3(robot.worldX, 0.3, robot.worldZ)];
      for (let i = robot.pathIdx; i < robot.path.length; i++) {
        const wp = gridToWorld(robot.path[i].r, robot.path[i].c, 0.3);
        pts.push(new THREE.Vector3(wp.x, 0.3, wp.z));
      }
      line.geometry.setFromPoints(pts);
      line.visible = true;
    }
  }

  _updateCoverage() {
    if (!this.layers.coverage || !this.swarm._coverageDirty) return;
    this.swarm._coverageDirty = false;

    const dummy = new THREE.Object3D();
    let idx = 0;
    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        if (this.swarm.sharedExplored[r][c] === DISCOVERY_STATE.EXPLORED) {
          const p = gridToWorld(r, c, 0.04);
          dummy.position.set(p.x, p.y, p.z);
          dummy.updateMatrix();
          this.coverageInst.setMatrixAt(idx++, dummy.matrix);
        }
      }
    }
    this.coverageInst.count = idx;
    this.coverageInst.instanceMatrix.needsUpdate = true;
  }

  _updateCommLinks(elapsed) {
    if (!this.layers.commLinks) return;

    const posAttr = this.commLines.geometry.getAttribute('position');
    let segCount = 0;
    const robots = this.swarm.robots;
    const rangeSq = COMM_RANGE_WORLD * COMM_RANGE_WORLD;

    for (let i = 0; i < robots.length; i++) {
      const a = robots[i];
      if (a.state === 'FAILED') continue;
      for (let j = i + 1; j < robots.length; j++) {
        const b = robots[j];
        if (b.state === 'FAILED') continue;
        const dx = a.worldX - b.worldX;
        const dz = a.worldZ - b.worldZ;
        if (dx * dx + dz * dz <= rangeSq) {
          posAttr.setXYZ(segCount * 2, a.worldX, 1.05, a.worldZ);
          posAttr.setXYZ(segCount * 2 + 1, b.worldX, 1.05, b.worldZ);
          segCount++;
        }
      }
    }

    this.commLines.geometry.setDrawRange(0, segCount * 2);
    posAttr.needsUpdate = true;
    this.commLines.material.opacity = 0.38 + Math.sin(elapsed * 5.0) * 0.14;
  }
}
