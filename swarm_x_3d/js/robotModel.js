/**
 * Procedural Low-Poly 3D Robot Models (Five Unique Variants).
 * Each model contains: Main chassis, 4 rotating wheels, sensor modules,
 * rotating LiDAR scanner, identification badge, battery bar, and detection ring.
 */
import * as THREE from 'three';
import { CELL_SIZE } from './config.js';

function createIdBadgeTexture(idText, accentCss) {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#0a1426';
  ctx.fillRect(0, 0, 128, 64);
  ctx.strokeStyle = accentCss;
  ctx.lineWidth = 4;
  ctx.strokeRect(2, 2, 124, 60);
  ctx.fillStyle = '#ffffff';
  ctx.font = 'bold 34px Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(idText, 64, 34);
  const tex = new THREE.CanvasTexture(canvas);
  tex.needsUpdate = true;
  return tex;
}

export function createStatusSprite(text, colorCss) {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 56;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(2.5, 0.55, 1);
  sprite.userData = { canvas, ctx, tex, colorCss, lastText: '' };
  updateStatusSprite(sprite, text, colorCss);
  return sprite;
}

export function updateStatusSprite(sprite, text, colorCss) {
  const ud = sprite.userData;
  if (ud.lastText === text && ud.colorCss === colorCss) return;
  ud.lastText = text;
  ud.colorCss = colorCss;
  const { canvas, ctx, tex } = ud;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = 'rgba(7, 13, 25, 0.85)';
  ctx.fillRect(4, 6, 248, 44);
  ctx.strokeStyle = colorCss;
  ctx.lineWidth = 2.5;
  ctx.strokeRect(4, 6, 248, 44);
  ctx.fillStyle = '#e8f2ff';
  ctx.font = 'bold 20px Segoe UI, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 128, 28);
  tex.needsUpdate = true;
}

export function createProceduralRobotMesh(spec) {
  const root = new THREE.Group();
  const darkMetal = new THREE.MeshLambertMaterial({ color: 0x1b2942 });
  const accentMat = new THREE.MeshLambertMaterial({ color: spec.colorHex });
  const wheelMat = new THREE.MeshLambertMaterial({ color: 0x0c111b });
  const sensorMat = new THREE.MeshBasicMaterial({ color: 0x80f3ff });

  // Ground shadow disc (cheap substitute for real-time shadow maps)
  const shadowDisc = new THREE.Mesh(
    new THREE.CircleGeometry(0.75, 14),
    new THREE.MeshBasicMaterial({ color: 0x02050c, transparent: true, opacity: 0.55 })
  );
  shadowDisc.rotation.x = -Math.PI / 2;
  shadowDisc.position.y = 0.03;
  root.add(shadowDisc);

  // 1. Main Chassis (unique low-poly silhouette per variant)
  const chassisGroup = new THREE.Group();
  if (spec.variant === 'wedge') {
    const base = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.34, 1.24), darkMetal);
    base.position.y = 0.34;
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.46, 0.55, 4), accentMat);
    nose.rotation.x = Math.PI / 2;
    nose.rotation.y = Math.PI / 4;
    nose.position.set(0, 0.34, 0.72);
    chassisGroup.add(base, nose);
  } else if (spec.variant === 'heavy') {
    const base = new THREE.Mesh(new THREE.BoxGeometry(1.12, 0.42, 1.25), darkMetal);
    base.position.y = 0.38;
    const bumper = new THREE.Mesh(new THREE.BoxGeometry(1.18, 0.16, 0.25), accentMat);
    bumper.position.set(0, 0.28, 0.65);
    const canopy = new THREE.Mesh(new THREE.BoxGeometry(0.84, 0.16, 0.85), accentMat);
    canopy.position.set(0, 0.64, -0.05);
    chassisGroup.add(base, bumper, canopy);
  } else if (spec.variant === 'mast') {
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.56, 0.64, 0.34, 6), darkMetal);
    base.position.y = 0.34;
    const collar = new THREE.Mesh(new THREE.CylinderGeometry(0.42, 0.52, 0.12, 6), accentMat);
    collar.position.y = 0.54;
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.09, 0.5, 6), darkMetal);
    mast.position.set(0, 0.82, -0.15);
    chassisGroup.add(base, collar, mast);
  } else if (spec.variant === 'twin') {
    const base = new THREE.Mesh(new THREE.BoxGeometry(0.98, 0.36, 1.18), darkMetal);
    base.position.y = 0.36;
    const leftPod = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.24, 1.0), accentMat);
    leftPod.position.set(-0.44, 0.52, 0.05);
    const rightPod = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.24, 1.0), accentMat);
    rightPod.position.set(0.44, 0.52, 0.05);
    chassisGroup.add(base, leftPod, rightPod);
  } else {
    // 'compact'
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.58, 0.62, 0.38, 8), accentMat);
    base.position.y = 0.36;
    const core = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.2, 0.88), darkMetal);
    core.position.y = 0.56;
    chassisGroup.add(base, core);
  }
  root.add(chassisGroup);

  // 2. Four Wheels
  const wheels = [];
  const wheelGeo = new THREE.CylinderGeometry(0.21, 0.21, 0.16, 10);
  wheelGeo.rotateZ(Math.PI / 2);
  const wheelOffsets = [
    [-0.56, 0.21, 0.42],
    [0.56, 0.21, 0.42],
    [-0.56, 0.21, -0.42],
    [0.56, 0.21, -0.42],
  ];
  for (const [wx, wy, wz] of wheelOffsets) {
    const wheel = new THREE.Mesh(wheelGeo, wheelMat);
    wheel.position.set(wx, wy, wz);
    const hub = new THREE.Mesh(
      new THREE.CylinderGeometry(0.09, 0.09, 0.18, 6).rotateZ(Math.PI / 2),
      accentMat
    );
    wheel.add(hub);
    root.add(wheel);
    wheels.push(wheel);
  }

  // 3. Sensor Modules (front stereo optical bar + side proximity pods)
  const frontBar = new THREE.Mesh(new THREE.BoxGeometry(0.52, 0.1, 0.14), sensorMat);
  frontBar.position.set(0, 0.44, 0.62);
  const sideL = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.22), sensorMat);
  sideL.position.set(-0.52, 0.44, 0.05);
  const sideR = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.22), sensorMat);
  sideR.position.set(0.52, 0.44, 0.05);
  root.add(frontBar, sideL, sideR);

  // 4. LiDAR Rotating Scanner
  const lidarGroup = new THREE.Group();
  const lidarY = spec.variant === 'mast' ? 1.08 : 0.72;
  lidarGroup.position.set(0, lidarY, 0);
  const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.19, 0.22, 0.16, 8), darkMetal);
  const lens = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.08, 0.28), accentMat);
  const beam = new THREE.Mesh(
    new THREE.ConeGeometry(0.45, 1.35, 8, 1, true),
    new THREE.MeshBasicMaterial({
      color: spec.colorHex,
      transparent: true,
      opacity: 0.18,
      side: THREE.DoubleSide,
    })
  );
  beam.rotation.x = -Math.PI / 2;
  beam.position.set(0, 0, 0.75);
  lidarGroup.add(turret, lens, beam);
  root.add(lidarGroup);

  // 5. Identification Number Plate
  const idTex = createIdBadgeTexture(spec.id, spec.colorCss);
  const idPlate = new THREE.Mesh(
    new THREE.PlaneGeometry(0.56, 0.28),
    new THREE.MeshBasicMaterial({ map: idTex })
  );
  idPlate.rotation.x = -Math.PI / 2;
  idPlate.position.set(0, spec.variant === 'heavy' ? 0.74 : 0.67, -0.32);
  root.add(idPlate);

  // 6. Battery Indicator Bar (dorsal/rear progress bar)
  const batBg = new THREE.Mesh(
    new THREE.BoxGeometry(0.64, 0.07, 0.1),
    new THREE.MeshBasicMaterial({ color: 0x09101c })
  );
  batBg.position.set(0, 0.63, -0.52);
  const batFillMat = new THREE.MeshBasicMaterial({ color: 0x00e676 });
  const batFill = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.055, 0.08), batFillMat);
  batFill.position.set(0, 0.64, -0.52);
  root.add(batBg, batFill);

  // 7. Obstacle Detection Radius Ring
  const radiusWorld = spec.sensorRadius * CELL_SIZE * 0.65;
  const detectRing = new THREE.Mesh(
    new THREE.RingGeometry(radiusWorld - 0.07, radiusWorld, 28),
    new THREE.MeshBasicMaterial({
      color: spec.colorHex,
      transparent: true,
      opacity: 0.26,
      side: THREE.DoubleSide,
    })
  );
  detectRing.rotation.x = -Math.PI / 2;
  detectRing.position.y = 0.05;
  root.add(detectRing);

  // 8. Floating Status Sprite
  const statusSprite = createStatusSprite(`${spec.id} READY`, spec.colorCss);
  statusSprite.position.set(0, 1.75, 0);
  root.add(statusSprite);

  return {
    root,
    wheels,
    lidarGroup,
    batFill,
    batFillMat,
    detectRing,
    statusSprite,
  };
}
