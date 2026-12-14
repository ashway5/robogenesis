/**
 * Robotics Simulator Exporters (Webots .wbt & Gazebo SDF .world).
 * Tuned for integrated Intel UHD Graphics (shadows disabled, merged/lightweight geometry).
 */
import { GRID_SIZE, METERS_PER_CELL, TRUTH_TYPE } from './config.js';

function cellToMeters(r, c) {
  const half = (GRID_SIZE * METERS_PER_CELL) / 2;
  const x = (c + 0.5) * METERS_PER_CELL - half;
  const z = (r + 0.5) * METERS_PER_CELL - half;
  return { x: Number(x.toFixed(3)), z: Number(z.toFixed(3)) };
}

export function exportWebotsWorld(world) {
  const arenaSize = (GRID_SIZE * METERS_PER_CELL).toFixed(2);
  const start = cellToMeters(world.dockCell.r, world.dockCell.c);
  const goal = world.hasGoal ? cellToMeters(world.goalCell.r, world.goalCell.c) : null;

  const lines = [
    '#VRML_SIM R2025a utf8',
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"',
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"',
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"',
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto"',
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/devices/slamtec/protos/RpLidarA2.proto"',
    '',
    'WorldInfo {',
    '  info [ "Exported from AeroClean Maze Studio" ]',
    '  basicTimeStep 32',
    '}',
    'Viewpoint {',
    '  orientation -0.65 0.54 0.53 1.45',
    '  position 0 11.5 8.5',
    '}',
    'TexturedBackground {}',
    'TexturedBackgroundLight {}',
    'RectangleArena {',
    `  floorSize ${arenaSize} ${arenaSize}`,
    `  floorTileSize 1.4 1.4`,
    '  wallHeight 0.55',
    '}',
    '',
    `# Robot Start (${world.dockCell.r}, ${world.dockCell.c})`,
    'TurtleBot3Burger {',
    `  translation ${start.x} ${-start.z} 0`,
    '  controller "webots_maze_controller"',
    '  extensionSlot [',
    '    RpLidarA2 { name "lidar" }',
    '  ]',
    '}',
    '',
  ];

  if (goal) {
    lines.push(
      'Solid {',
      `  translation ${goal.x} ${-goal.z} 0.01`,
      '  children [',
      '    Shape {',
      '      appearance PBRAppearance { baseColor 0.66 0.33 0.97 emissiveColor 0.45 0.15 0.85 roughness 0.4 }',
      `      geometry Cylinder { height 0.02 radius ${(METERS_PER_CELL * 0.4).toFixed(3)} }`,
      '    }',
      '  ]',
      '  name "maze_goal_beacon"',
      '}',
      ''
    );
  }

  let wallIdx = 0;
  const wallH = 0.5;
  for (let r = 1; r < GRID_SIZE - 1; r++) {
    for (let c = 1; c < GRID_SIZE - 1; c++) {
      const t = world.truthGrid[r][c];
      if (t !== TRUTH_TYPE.WALL && t !== TRUTH_TYPE.FURNITURE) continue;
      const p = cellToMeters(r, c);
      wallIdx++;
      lines.push(
        'Solid {',
        `  translation ${p.x} ${-p.z} ${(wallH / 2).toFixed(3)}`,
        '  children [',
        '    Shape {',
        '      appearance PBRAppearance { baseColor 0.22 0.28 0.38 roughness 0.8 metalness 0 }',
        `      geometry Box { size ${METERS_PER_CELL} ${METERS_PER_CELL} ${wallH} }`,
        '    }',
        '  ]',
        `  name "wall_${wallIdx}"`,
        `  boundingObject Box { size ${METERS_PER_CELL} ${METERS_PER_CELL} ${wallH} }`,
        '}'
      );
    }
  }

  return lines.join('\n');
}

export function exportGazeboWorld(world) {
  const arenaSize = (GRID_SIZE * METERS_PER_CELL).toFixed(2);
  const start = cellToMeters(world.dockCell.r, world.dockCell.c);
  const goal = world.hasGoal ? cellToMeters(world.goalCell.r, world.goalCell.c) : null;

  const wallModels = [];
  let wallIdx = 0;
  const wallH = 0.5;
  for (let r = 0; r < GRID_SIZE; r++) {
    for (let c = 0; c < GRID_SIZE; c++) {
      const t = world.truthGrid[r][c];
      if (t !== TRUTH_TYPE.WALL && t !== TRUTH_TYPE.FURNITURE) continue;
      const p = cellToMeters(r, c);
      wallIdx++;
      wallModels.push(`
    <model name="wall_${wallIdx}">
      <static>true</static>
      <pose>${p.x} ${-p.z} ${(wallH / 2).toFixed(3)} 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>${METERS_PER_CELL} ${METERS_PER_CELL} ${wallH}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>${METERS_PER_CELL} ${METERS_PER_CELL} ${wallH}</size></box></geometry>
          <material><ambient>0.22 0.28 0.38 1</ambient><diffuse>0.25 0.32 0.42 1</diffuse></material>
        </visual>
      </link>
    </model>`);
    }
  }

  const goalModel = goal
    ? `
    <model name="maze_goal">
      <static>true</static>
      <pose>${goal.x} ${-goal.z} 0.01 0 0 0</pose>
      <link name="link">
        <visual name="vis">
          <geometry><cylinder><radius>${(METERS_PER_CELL * 0.4).toFixed(3)}</radius><length>0.02</length></cylinder></geometry>
          <material><ambient>0.66 0.33 0.97 1</ambient><emissive>0.4 0.1 0.8 1</emissive></material>
        </visual>
      </link>
    </model>`
    : '';

  return `<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="aeroclean_maze_world">
    <scene>
      <ambient>0.7 0.75 0.8 1</ambient>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>${arenaSize} ${arenaSize}</size></plane></geometry></collision>
        <visual name="vis">
          <geometry><plane><normal>0 0 1</normal><size>${arenaSize} ${arenaSize}</size></plane></geometry>
          <material><ambient>0.12 0.15 0.2 1</ambient><diffuse>0.12 0.15 0.2 1</diffuse></material>
        </visual>
      </link>
    </model>
    <!-- Start pose: ${start.x}, ${-start.z} -->${goalModel}${wallModels.join('')}
  </world>
</sdf>`;
}
