/**
 * 2D Precision Maze Designer Dialog (28x28 Interactive Grid).
 */
import { GRID_SIZE, TRUTH_TYPE } from './config.js';

export function initMazeEditor(world, onApply) {
  const dialog = document.getElementById('editor-dialog');
  const canvas = document.getElementById('editor-canvas');
  const ctx = canvas.getContext('2d');
  const cellPx = canvas.width / GRID_SIZE;

  let brush = 'WALL';
  let draftGrid = [];
  let draftStart = { r: 1, c: 1 };
  let draftGoal = { r: GRID_SIZE - 2, c: GRID_SIZE - 2 };
  let drawing = false;

  function cloneFromWorld() {
    draftGrid = world.truthGrid.map((row) =>
      row.map((v) => (v === TRUTH_TYPE.FURNITURE ? TRUTH_TYPE.WALL : v))
    );
    draftStart = { ...world.dockCell };
    draftGoal = world.hasGoal ? { ...world.goalCell } : { r: GRID_SIZE - 2, c: GRID_SIZE - 2 };
    render();
  }

  function render() {
    ctx.fillStyle = '#090d14';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const t = draftGrid[r][c];
        if (r === draftStart.r && c === draftStart.c) ctx.fillStyle = '#22c55e';
        else if (r === draftGoal.r && c === draftGoal.c) ctx.fillStyle = '#a855f7';
        else if (t === TRUTH_TYPE.WALL) ctx.fillStyle = '#475569';
        else if (t === TRUTH_TYPE.CARPET) ctx.fillStyle = '#1e3a5f';
        else ctx.fillStyle = '#111827';
        ctx.fillRect(c * cellPx, r * cellPx, cellPx - 1, cellPx - 1);
      }
    }
  }

  function paintAt(e) {
    const rect = canvas.getBoundingClientRect();
    const c = Math.floor(((e.clientX - rect.left) / rect.width) * GRID_SIZE);
    const r = Math.floor(((e.clientY - rect.top) / rect.height) * GRID_SIZE);
    if (r <= 0 || r >= GRID_SIZE - 1 || c <= 0 || c >= GRID_SIZE - 1) return;

    if (brush === 'DOCK') {
      draftGrid[draftStart.r][draftStart.c] = TRUTH_TYPE.FREE;
      draftStart = { r, c };
      draftGrid[r][c] = TRUTH_TYPE.DOCK;
    } else if (brush === 'GOAL') {
      draftGrid[draftGoal.r][draftGoal.c] = TRUTH_TYPE.FREE;
      draftGoal = { r, c };
      draftGrid[r][c] = TRUTH_TYPE.GOAL;
    } else if (r !== draftStart.r || c !== draftStart.c) {
      if (r !== draftGoal.r || c !== draftGoal.c) {
        draftGrid[r][c] =
          brush === 'WALL' ? TRUTH_TYPE.WALL : brush === 'CARPET' ? TRUTH_TYPE.CARPET : TRUTH_TYPE.FREE;
      }
    }
    render();
  }

  document.querySelectorAll('[data-ed-brush]').forEach((btn) => {
    btn.addEventListener('click', () => {
      brush = btn.dataset.edBrush;
      document.querySelectorAll('[data-ed-brush]').forEach((b) => b.classList.toggle('active', b === btn));
    });
  });

  document.getElementById('btn-ed-clear').addEventListener('click', () => {
    for (let r = 1; r < GRID_SIZE - 1; r++) {
      for (let c = 1; c < GRID_SIZE - 1; c++) {
        draftGrid[r][c] = TRUTH_TYPE.FREE;
      }
    }
    draftGrid[draftStart.r][draftStart.c] = TRUTH_TYPE.DOCK;
    draftGrid[draftGoal.r][draftGoal.c] = TRUTH_TYPE.GOAL;
    render();
  });

  canvas.addEventListener('pointerdown', (e) => {
    drawing = true;
    paintAt(e);
  });
  canvas.addEventListener('pointermove', (e) => {
    if (drawing) paintAt(e);
  });
  window.addEventListener('pointerup', () => {
    drawing = false;
  });

  document.getElementById('btn-open-editor').addEventListener('click', () => {
    cloneFromWorld();
    dialog.showModal();
  });

  document.getElementById('btn-ed-cancel').addEventListener('click', () => dialog.close());
  document.getElementById('btn-ed-apply').addEventListener('click', () => {
    onApply(draftGrid, draftStart, draftGoal);
    dialog.close();
  });
}
