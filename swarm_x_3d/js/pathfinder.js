/**
 * Grid A* Pathfinding on the Shared Swarm Occupancy Map.
 * Treats unknown cells optimistically with a mild uncertainty cost,
 * and supports dynamic obstacle avoidance sets.
 */
import { CELL_TYPE, DISCOVERY_STATE, GRID_SIZE } from './config.js';

const DIRS = [
  [-1, 0],
  [1, 0],
  [0, -1],
  [0, 1],
];

export function astarPath(start, goal, knownGrid, exploredGrid, avoidSet = null) {
  if (start.r === goal.r && start.c === goal.c) {
    return [{ r: start.r, c: start.c }];
  }

  const key = (r, c) => r * GRID_SIZE + c;
  const startKey = key(start.r, start.c);
  const goalKey = key(goal.r, goal.c);

  const gScore = new Float32Array(GRID_SIZE * GRID_SIZE).fill(Infinity);
  const cameFrom = new Int32Array(GRID_SIZE * GRID_SIZE).fill(-1);
  const closed = new Uint8Array(GRID_SIZE * GRID_SIZE);

  gScore[startKey] = 0;
  // Simple binary min-heap for fast low-overhead execution
  const open = [{ k: startKey, r: start.r, c: start.c, f: Math.abs(goal.r - start.r) + Math.abs(goal.c - start.c), dirIdx: -1 }];

  const push = (node) => {
    open.push(node);
    let i = open.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (open[p].f <= open[i].f) break;
      [open[p], open[i]] = [open[i], open[p]];
      i = p;
    }
  };

  const pop = () => {
    const top = open[0];
    const last = open.pop();
    if (open.length > 0) {
      open[0] = last;
      let i = 0;
      while (true) {
        let smallest = i;
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        if (l < open.length && open[l].f < open[smallest].f) smallest = l;
        if (r < open.length && open[r].f < open[smallest].f) smallest = r;
        if (smallest === i) break;
        [open[i], open[smallest]] = [open[smallest], open[i]];
        i = smallest;
      }
    }
    return top;
  };

  while (open.length > 0) {
    const cur = pop();
    if (closed[cur.k]) continue;
    if (cur.k === goalKey) {
      const path = [];
      let trace = goalKey;
      while (trace !== -1) {
        path.push({ r: Math.floor(trace / GRID_SIZE), c: trace % GRID_SIZE });
        trace = cameFrom[trace];
      }
      path.reverse();
      return path;
    }
    closed[cur.k] = 1;

    for (let d = 0; d < 4; d++) {
      const nr = cur.r + DIRS[d][0];
      const nc = cur.c + DIRS[d][1];
      if (nr < 0 || nr >= GRID_SIZE || nc < 0 || nc >= GRID_SIZE) continue;

      const nk = key(nr, nc);
      if (closed[nk]) continue;

      const cellKnown = knownGrid[nr][nc];
      const isExplored = exploredGrid[nr][nc] === DISCOVERY_STATE.EXPLORED;
      if (isExplored && (cellKnown === CELL_TYPE.WALL || cellKnown === CELL_TYPE.RUBBLE)) {
        continue;
      }

      if (avoidSet && avoidSet.has(`${nr},${nc}`) && !(nr === goal.r && nc === goal.c)) {
        continue;
      }

      let stepCost = 1.0;
      if (!isExplored) stepCost += 0.35;
      if (cur.dirIdx !== -1 && cur.dirIdx !== d) stepCost += 0.15;

      const tentativeG = gScore[cur.k] + stepCost;
      if (tentativeG < gScore[nk]) {
        gScore[nk] = tentativeG;
        cameFrom[nk] = cur.k;
        const h = Math.abs(goal.r - nr) + Math.abs(goal.c - nc);
        push({ k: nk, r: nr, c: nc, f: tentativeG + h, dirIdx: d });
      }
    }
  }

  return [];
}
