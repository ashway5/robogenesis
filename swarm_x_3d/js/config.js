/**
 * Central configuration for SWARM-X 3D.
 * Tuned for smooth WebGL performance on integrated graphics (Windows 11).
 */

export const GRID_SIZE = 24;
export const CELL_SIZE = 2.0; // World units per grid cell
export const HALF_WORLD = (GRID_SIZE * CELL_SIZE) / 2;

export const CELL_TYPE = {
  FREE: 0,
  WALL: 1,
  RUBBLE: 2,
  RESCUE_ZONE: 3,
  CHARGER: 4,
};

export const DISCOVERY_STATE = {
  UNKNOWN: 0,
  EXPLORED: 1,
};

export const ROBOT_SPECS = [
  {
    id: 'R1',
    name: 'R1-APEX',
    role: 'Vanguard Scout',
    colorHex: 0x00e5ff,
    colorCss: '#00e5ff',
    variant: 'wedge',
    speed: 4.3,
    sensorRadius: 4,
    startCell: { r: 2, c: 2 },
  },
  {
    id: 'R2',
    name: 'R2-BLAZE',
    role: 'Heavy Rescue',
    colorHex: 0xffb300,
    colorCss: '#ffb300',
    variant: 'heavy',
    speed: 3.7,
    sensorRadius: 4,
    startCell: { r: 2, c: 5 },
  },
  {
    id: 'R3',
    name: 'R3-SCOUT',
    role: 'Recon Drone-Rover',
    colorHex: 0x00e676,
    colorCss: '#00e676',
    variant: 'mast',
    speed: 4.6,
    sensorRadius: 5,
    startCell: { r: 5, c: 2 },
  },
  {
    id: 'R4',
    name: 'R4-TITAN',
    role: 'Payload Carrier',
    colorHex: 0xb388ff,
    colorCss: '#b388ff',
    variant: 'twin',
    speed: 3.9,
    sensorRadius: 4,
    startCell: { r: 4, c: 4 },
  },
  {
    id: 'R5',
    name: 'R5-PULSE',
    role: 'Relay & Triage',
    colorHex: 0xff4081,
    colorCss: '#ff4081',
    variant: 'compact',
    speed: 4.1,
    sensorRadius: 4,
    startCell: { r: 1, c: 4 },
  },
];

export const COMM_RANGE_WORLD = 17.5;
export const BATTERY_LOW_THRESHOLD = 26;
export const BATTERY_FULL_THRESHOLD = 95;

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
