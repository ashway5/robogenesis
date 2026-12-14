/**
 * Maze Import / Export Utilities (.txt ASCII, .json, and .png/.jpg image-to-maze).
 */
import { GRID_SIZE, TRUTH_TYPE } from './config.js';

function createEmptyGrid() {
  return Array.from({ length: GRID_SIZE }, (_, r) =>
    Array.from({ length: GRID_SIZE }, (_, c) =>
      r === 0 || r === GRID_SIZE - 1 || c === 0 || c === GRID_SIZE - 1 ? TRUTH_TYPE.WALL : TRUTH_TYPE.FREE
    )
  );
}

export function parseTextMaze(text) {
  const rawLines = text
    .replace(/\r/g, '')
    .split('\n')
    .filter((l) => l.length > 0);
  if (rawLines.length === 0) throw new Error('Empty maze text file.');

  const srcH = rawLines.length;
  const srcW = Math.max(...rawLines.map((l) => l.length));
  const grid = createEmptyGrid();
  let start = null;
  let goal = null;

  for (let r = 1; r < GRID_SIZE - 1; r++) {
    const sr = Math.min(srcH - 1, Math.floor(((r - 1) / (GRID_SIZE - 2)) * srcH));
    const line = rawLines[sr] || '';
    for (let c = 1; c < GRID_SIZE - 1; c++) {
      const sc = Math.min(srcW - 1, Math.floor(((c - 1) / (GRID_SIZE - 2)) * srcW));
      const ch = line[sc] || ' ';
      if (ch === '#' || ch === '1' || ch === '█' || ch === 'W') {
        grid[r][c] = TRUTH_TYPE.WALL;
      } else if (ch === '~' || ch === 'C') {
        grid[r][c] = TRUTH_TYPE.CARPET;
      } else if (ch === 'S' || ch === 's' || ch === 'D') {
        grid[r][c] = TRUTH_TYPE.DOCK;
        if (!start) start = { r, c };
      } else if (ch === 'G' || ch === 'g' || ch === 'E') {
        grid[r][c] = TRUTH_TYPE.GOAL;
        if (!goal) goal = { r, c };
      } else {
        grid[r][c] = TRUTH_TYPE.FREE;
      }
    }
  }

  return {
    grid,
    start: start || findNearestFree(grid, 1, 1),
    goal: goal || findNearestFree(grid, GRID_SIZE - 2, GRID_SIZE - 2),
  };
}

export function parseJsonMaze(jsonStr) {
  const data = JSON.parse(jsonStr);
  const src = Array.isArray(data) ? data : data.grid;
  if (!Array.isArray(src) || src.length === 0) {
    throw new Error('JSON maze must be a 2D array or { grid, start, goal }.');
  }

  const grid = createEmptyGrid();
  const srcH = src.length;
  const srcW = src[0].length || 1;
  let start = data.start || null;
  let goal = data.goal || null;

  for (let r = 1; r < GRID_SIZE - 1; r++) {
    const sr = Math.min(srcH - 1, Math.floor((r / GRID_SIZE) * srcH));
    for (let c = 1; c < GRID_SIZE - 1; c++) {
      const sc = Math.min(srcW - 1, Math.floor((c / GRID_SIZE) * srcW));
      const v = src[sr][sc];
      if (v === TRUTH_TYPE.WALL || v === 1 || v === '#' || v === 'W') {
        grid[r][c] = TRUTH_TYPE.WALL;
      } else if (v === TRUTH_TYPE.CARPET || v === 3 || v === '~') {
        grid[r][c] = TRUTH_TYPE.CARPET;
      } else if (v === TRUTH_TYPE.DOCK || v === 4 || v === 'S') {
        grid[r][c] = TRUTH_TYPE.DOCK;
        if (!start) start = { r, c };
      } else if (v === TRUTH_TYPE.GOAL || v === 5 || v === 'G') {
        grid[r][c] = TRUTH_TYPE.GOAL;
        if (!goal) goal = { r, c };
      } else {
        grid[r][c] = TRUTH_TYPE.FREE;
      }
    }
  }

  return {
    grid,
    start: start || findNearestFree(grid, 1, 1),
    goal: goal || findNearestFree(grid, GRID_SIZE - 2, GRID_SIZE - 2),
  };
}

export function parseImageMaze(file) {
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(file);
    const img = new Image();
    img.onload = () => {
      try {
        const canvas = document.createElement('canvas');
        canvas.width = GRID_SIZE;
        canvas.height = GRID_SIZE;
        const ctx = canvas.getContext('2d');
        ctx.drawImage(img, 0, 0, GRID_SIZE, GRID_SIZE);
        const { data } = ctx.getImageData(0, 0, GRID_SIZE, GRID_SIZE);

        const grid = createEmptyGrid();
        for (let r = 1; r < GRID_SIZE - 1; r++) {
          for (let c = 1; c < GRID_SIZE - 1; c++) {
            const idx = (r * GRID_SIZE + c) * 4;
            const lum = 0.299 * data[idx] + 0.587 * data[idx + 1] + 0.114 * data[idx + 2];
            grid[r][c] = lum < 115 ? TRUTH_TYPE.WALL : TRUTH_TYPE.FREE;
          }
        }
        URL.revokeObjectURL(url);
        resolve({
          grid,
          start: findNearestFree(grid, 1, 1),
          goal: findNearestFree(grid, GRID_SIZE - 2, GRID_SIZE - 2),
        });
      } catch (err) {
        URL.revokeObjectURL(url);
        reject(err);
      }
    };
    img.onerror = () => {
      URL.revokeObjectURL(url);
      reject(new Error('Failed to decode maze image.'));
    };
    img.src = url;
  });
}

function findNearestFree(grid, tr, tc) {
  let best = { r: tr, c: tc };
  let bestDist = Infinity;
  for (let r = 1; r < GRID_SIZE - 1; r++) {
    for (let c = 1; c < GRID_SIZE - 1; c++) {
      if (grid[r][c] !== TRUTH_TYPE.WALL && grid[r][c] !== TRUTH_TYPE.FURNITURE) {
        const d = Math.abs(r - tr) + Math.abs(c - tc);
        if (d < bestDist) {
          bestDist = d;
          best = { r, c };
        }
      }
    }
  }
  return best;
}

export function exportMazeText(world) {
  const lines = [];
  for (let r = 0; r < GRID_SIZE; r++) {
    let row = '';
    for (let c = 0; c < GRID_SIZE; c++) {
      if (r === world.dockCell.r && c === world.dockCell.c) row += 'S';
      else if (world.hasGoal && r === world.goalCell.r && c === world.goalCell.c) row += 'G';
      else if (world.truthGrid[r][c] === TRUTH_TYPE.WALL || world.truthGrid[r][c] === TRUTH_TYPE.FURNITURE) row += '#';
      else if (world.truthGrid[r][c] === TRUTH_TYPE.CARPET) row += '~';
      else row += '.';
    }
    lines.push(row);
  }
  return lines.join('\n');
}

export function exportMazeJson(world) {
  return JSON.stringify(
    {
      format: 'aeroclean_maze_v1',
      grid_size: GRID_SIZE,
      start: world.dockCell,
      goal: world.hasGoal ? world.goalCell : null,
      grid: world.truthGrid,
    },
    null,
    2
  );
}
