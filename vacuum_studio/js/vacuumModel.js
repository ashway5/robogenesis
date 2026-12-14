/**
 * Sleek Commercial Autonomous Robot Vacuum 3D Model (Procedural Low-Poly).
 * Includes: circular chassis, aluminum trim, raised LiDAR turret with scan cone,
 * dual spinning side brushes, front ToF/bumper strip, drive wheels, and LED status ring.
 */
import * as THREE from 'three';

export function createVacuumModel() {
  const root = new THREE.Group();

  // Soft contact shadow disc (cheap substitute for shadow maps)
  const shadow = new THREE.Mesh(
    new THREE.CircleGeometry(0.36, 20),
    new THREE.MeshBasicMaterial({ color: 0x03060c, transparent: true, opacity: 0.55 })
  );
  shadow.rotation.x = -Math.PI / 2;
  shadow.position.y = 0.008;
  root.add(shadow);

  // Main body disc
  const body = new THREE.Mesh(
    new THREE.CylinderGeometry(0.30, 0.31, 0.09, 24),
    new THREE.MeshLambertMaterial({ color: 0x1e2631 })
  );
  body.position.y = 0.065;
  root.add(body);

  // Brushed top plate
  const topPlate = new THREE.Mesh(
    new THREE.CylinderGeometry(0.26, 0.27, 0.018, 24),
    new THREE.MeshLambertMaterial({ color: 0x2b3646 })
  );
  topPlate.position.y = 0.114;
  root.add(topPlate);

  // Glowing Status LED Ring
  const ledMat = new THREE.MeshBasicMaterial({ color: 0x14b8a6 });
  const ledRing = new THREE.Mesh(
    new THREE.RingGeometry(0.24, 0.265, 28),
    new THREE.MeshBasicMaterial({ color: 0x14b8a6, side: THREE.DoubleSide })
  );
  ledRing.material = ledMat;
  ledRing.rotation.x = -Math.PI / 2;
  ledRing.position.y = 0.125;
  root.add(ledRing);

  // Front Bumper + Optical ToF Window (+Z is forward)
  const bumper = new THREE.Mesh(
    new THREE.CylinderGeometry(0.315, 0.315, 0.055, 18, 1, true, -Math.PI * 0.42, Math.PI * 0.84),
    new THREE.MeshLambertMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
  );
  bumper.position.y = 0.055;
  const tofWindow = new THREE.Mesh(
    new THREE.BoxGeometry(0.12, 0.025, 0.03),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
  );
  tofWindow.position.set(0, 0.065, 0.305);
  root.add(bumper, tofWindow);

  // Dual Drive Wheels (recessed slightly under chassis)
  const wheelGeo = new THREE.CylinderGeometry(0.055, 0.055, 0.04, 12);
  wheelGeo.rotateZ(Math.PI / 2);
  const wheelMat = new THREE.MeshLambertMaterial({ color: 0x090d14 });
  const leftWheel = new THREE.Mesh(wheelGeo, wheelMat);
  leftWheel.position.set(-0.22, 0.04, 0);
  const rightWheel = new THREE.Mesh(wheelGeo, wheelMat);
  rightWheel.position.set(0.22, 0.04, 0);
  root.add(leftWheel, rightWheel);

  // Dual Spinning Side Sweeper Brushes (front-left & front-right)
  const brushes = [];
  const armGeo = new THREE.BoxGeometry(0.18, 0.008, 0.012);
  const brushMat = new THREE.MeshBasicMaterial({ color: 0x94a3b8 });
  for (const sx of [-0.21, 0.21]) {
    const brushGroup = new THREE.Group();
    brushGroup.position.set(sx, 0.018, 0.22);
    for (let a = 0; a < 3; a++) {
      const arm = new THREE.Mesh(armGeo, brushMat);
      arm.rotation.y = (a * Math.PI) / 3;
      brushGroup.add(arm);
    }
    root.add(brushGroup);
    brushes.push(brushGroup);
  }

  // Raised LiDAR Turret Dome + Rotating Laser Scanner
  const turretBase = new THREE.Mesh(
    new THREE.CylinderGeometry(0.095, 0.105, 0.048, 16),
    new THREE.MeshLambertMaterial({ color: 0x111827 })
  );
  turretBase.position.set(0, 0.142, -0.03);
  root.add(turretBase);

  const lidarHead = new THREE.Group();
  lidarHead.position.set(0, 0.145, -0.03);
  const scannerRotor = new THREE.Mesh(
    new THREE.BoxGeometry(0.05, 0.024, 0.16),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
  );
  const scanBeam = new THREE.Mesh(
    new THREE.ConeGeometry(0.32, 1.4, 10, 1, true),
    new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.12,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  scanBeam.rotation.x = -Math.PI / 2;
  scanBeam.position.set(0, 0, 0.72);
  lidarHead.add(scannerRotor, scanBeam);
  root.add(lidarHead);

  return {
    root,
    ledMat,
    lidarHead,
    brushes,
    leftWheel,
    rightWheel,
  };
}
