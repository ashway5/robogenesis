/**
 * Lightweight 3D SLAM Map & Planned Trajectory Visualization Overlays.
 * Renders:
 * - Discovered Free / Cleaned / No-Go occupancy cells via InstancedMesh
 * - Planned A* / Boustrophedon route line above floor
 */
import * as THREE from 'three';
import { CELL_SIZE, GRID_SIZE, MAP_STATE, MAX_GRID_SIZE, gridToWorld } from './config.js';

export class SlamOverlay {
  constructor(scene) {
    this.scene = scene;
    this.showSlamMap = true;
    this.showPath = true;

    const tileGeo = new THREE.PlaneGeometry(CELL_SIZE * 0.92, CELL_SIZE * 0.92);
    tileGeo.rotateX(-Math.PI / 2);

    this.cleanedInst = new THREE.InstancedMesh(
      tileGeo,
      new THREE.MeshBasicMaterial({ color: 0x14b8a6, transparent: true, opacity: 0.24, depthWrite: false }),
      MAX_GRID_SIZE * MAX_GRID_SIZE
    );
    this.freeInst = new THREE.InstancedMesh(
      tileGeo,
      new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.08, depthWrite: false }),
      MAX_GRID_SIZE * MAX_GRID_SIZE
    );
    this.nogoInst = new THREE.InstancedMesh(
      tileGeo,
      new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.42, depthWrite: false }),
      MAX_GRID_SIZE * MAX_GRID_SIZE
    );

    this.cleanedInst.count = 0;
    this.freeInst.count = 0;
    this.nogoInst.count = 0;
    this.scene.add(this.freeInst, this.cleanedInst, this.nogoInst);

    this.pathLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9 })
    );
    this.pathLine2 = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.85 })
    );
    this.optimalLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.95 })
    );
    this.optimalLine.visible = false;
    this.pathLine2.visible = false;
    this.scene.add(this.pathLine, this.pathLine2, this.optimalLine);
  }

  setVisible(slamVisible, pathVisible) {
    this.showSlamMap = slamVisible;
    this.showPath = pathVisible;
    this.freeInst.visible = slamVisible;
    this.cleanedInst.visible = slamVisible;
    this.nogoInst.visible = slamVisible;
    this.pathLine.visible = pathVisible;
  }

  setOptimalPath(cells) {
    if (!cells || cells.length < 2) {
      this.optimalLine.visible = false;
      return;
    }
    const pts = cells.map((c) => {
      const wp = gridToWorld(c.r, c.c, 0.11);
      return new THREE.Vector3(wp.x, 0.11, wp.z);
    });
    this.optimalLine.geometry.setFromPoints(pts);
    this.optimalLine.visible = this.showPath;
  }

  update(slam, ai, ai2 = null) {
    if (this.showSlamMap && slam.dirty) {
      slam.dirty = false;
      const dummy = new THREE.Object3D();
      let cleanIdx = 0;
      let freeIdx = 0;
      let nogoIdx = 0;

      for (let r = 0; r < GRID_SIZE; r++) {
        for (let c = 0; c < GRID_SIZE; c++) {
          const s = slam.map[r][c];
          if (s === MAP_STATE.CLEANED) {
            const p = gridToWorld(r, c, 0.02);
            dummy.position.set(p.x, p.y, p.z);
            dummy.updateMatrix();
            this.cleanedInst.setMatrixAt(cleanIdx++, dummy.matrix);
          } else if (s === MAP_STATE.FREE || s === MAP_STATE.CARPET) {
            const p = gridToWorld(r, c, 0.016);
            dummy.position.set(p.x, p.y, p.z);
            dummy.updateMatrix();
            this.freeInst.setMatrixAt(freeIdx++, dummy.matrix);
          } else if (s === MAP_STATE.NOGO) {
            const p = gridToWorld(r, c, 0.025);
            dummy.position.set(p.x, p.y, p.z);
            dummy.updateMatrix();
            this.nogoInst.setMatrixAt(nogoIdx++, dummy.matrix);
          }
        }
      }

      this.cleanedInst.count = cleanIdx;
      this.freeInst.count = freeIdx;
      this.nogoInst.count = nogoIdx;
      this.cleanedInst.instanceMatrix.needsUpdate = true;
      this.freeInst.instanceMatrix.needsUpdate = true;
      this.nogoInst.instanceMatrix.needsUpdate = true;
    }

    if (this.showPath) {
      if (!ai.path || ai.pathIdx >= ai.path.length) {
        this.pathLine.visible = false;
      } else {
        const pts = [new THREE.Vector3(ai.worldX, 0.08, ai.worldZ)];
        for (let i = ai.pathIdx; i < ai.path.length; i++) {
          const wp = gridToWorld(ai.path[i].r, ai.path[i].c, 0.08);
          pts.push(new THREE.Vector3(wp.x, 0.08, wp.z));
        }
        this.pathLine.geometry.setFromPoints(pts);
        this.pathLine.visible = true;
      }
      if (ai2 && ai2.path && ai2.pathIdx < ai2.path.length) {
        const pts2 = [new THREE.Vector3(ai2.worldX, 0.09, ai2.worldZ)];
        for (let i = ai2.pathIdx; i < ai2.path.length; i++) {
          const wp = gridToWorld(ai2.path[i].r, ai2.path[i].c, 0.09);
          pts2.push(new THREE.Vector3(wp.x, 0.09, wp.z));
        }
        this.pathLine2.geometry.setFromPoints(pts2);
        this.pathLine2.visible = true;
      } else {
        this.pathLine2.visible = false;
      }
    } else {
      this.pathLine.visible = false;
      this.pathLine2.visible = false;
      this.optimalLine.visible = false;
    }
  }
}
