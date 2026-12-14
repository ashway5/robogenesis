/**
 * AeroClean Studio UI Controller:
 * - Tab switching (Mission / Hardware / Logs)
 * - Live Telemetry Strip & State Pill
 * - 2D SLAM Mini-Map Renderer
 * - Live HAL JSON Packet Inspector
 */
import { GRID_SIZE, MAP_STATE, STATE_COLORS } from './config.js';

export class StudioUI {
  constructor() {
    this.el = {
      topStatePill: document.getElementById('top-state-pill'),
      halBadge: document.getElementById('hal-badge'),
      halStatusLine: document.getElementById('hal-status-line'),
      halOutJson: document.getElementById('hal-out-json'),
      halInJson: document.getElementById('hal-in-json'),
      minimapPct: document.getElementById('minimap-pct'),
      minimapCanvas: document.getElementById('minimap-canvas'),
      tCleaned: document.getElementById('t-cleaned'),
      tArea: document.getElementById('t-area'),
      tMapped: document.getElementById('t-mapped'),
      tBattery: document.getElementById('t-battery'),
      tSuction: document.getElementById('t-suction'),
      tAvoid: document.getElementById('t-avoid'),
      tReplans: document.getElementById('t-replans'),
      tTime: document.getElementById('t-time'),
      tFps: document.getElementById('t-fps'),
      eventList: document.getElementById('event-list'),
      docsDialog: document.getElementById('docs-dialog'),
    };
    this.minimapCtx = this.el.minimapCanvas.getContext('2d');
    this._lastLogSig = '';
    this._lastJsonUpdate = 0;

    this._initTabs();
  }

  _initTabs() {
    const tabs = [
      ['tab-mission', 'pane-mission'],
      ['tab-hardware', 'pane-hardware'],
      ['tab-logs', 'pane-logs'],
    ];
    for (const [btnId, paneId] of tabs) {
      document.getElementById(btnId).addEventListener('click', () => {
        for (const [bId, pId] of tabs) {
          const active = bId === btnId;
          const btn = document.getElementById(bId);
          btn.classList.toggle('active', active);
          btn.setAttribute('aria-selected', String(active));
          document.getElementById(pId).hidden = !active;
        }
      });
    }
  }

  update(ai, slam, hal, fps) {
    const m = ai.getMetrics();
    const stateCol = STATE_COLORS[m.state] || '#14b8a6';

    this.el.topStatePill.textContent = m.state;
    this.el.topStatePill.style.color = stateCol;
    this.el.topStatePill.style.borderColor = stateCol;

    this.el.tCleaned.textContent = `${m.cleanedPct.toFixed(1)}%`;
    this.el.tArea.textContent = `${m.areaSqM.toFixed(1)} m\u00b2`;
    this.el.tMapped.textContent = `${m.mappedPct.toFixed(1)}%`;
    this.el.tBattery.textContent = `${m.battery.toFixed(0)}%`;
    this.el.tSuction.textContent = m.suctionPa > 0 ? `${m.suctionPa} Pa` : '0 Pa';
    this.el.tAvoid.textContent = `${m.avoidances}`;
    this.el.tReplans.textContent = `${m.replans}`;
    this.el.tTime.textContent = `${m.elapsedSec.toFixed(1)}s`;
    this.el.tFps.textContent = `${Math.round(fps)}`;
    this.el.minimapPct.textContent = `${m.mappedPct.toFixed(0)}%`;

    // Hardware status
    this.el.halBadge.textContent = hal.connected ? 'HAL: WS Live' : 'HAL: Digital Twin';
    this.el.halBadge.classList.toggle('connected', hal.connected);
    this.el.halStatusLine.textContent = hal.statusText;

    const now = performance.now();
    if (now - this._lastJsonUpdate > 200) {
      this._lastJsonUpdate = now;
      if (hal.latestOutbound) {
        this.el.halOutJson.textContent = JSON.stringify(hal.latestOutbound, null, 2);
      }
      if (hal.latestInbound) {
        this.el.halInJson.textContent = JSON.stringify(hal.latestInbound, null, 2);
      }
    }

    // Logs
    const sig = ai.logs[0] ? `${ai.logs.length}:${ai.logs[0].time}:${ai.logs[0].message}` : '0';
    if (sig !== this._lastLogSig) {
      this._lastLogSig = sig;
      this.el.eventList.innerHTML = '';
      for (const entry of ai.logs.slice(0, 30)) {
        const li = document.createElement('li');
        li.className = `lvl-${entry.level}`;
        li.textContent = `[${entry.time}] ${entry.message}`;
        this.el.eventList.appendChild(li);
      }
    }

    // 2D SLAM Minimap
    this._drawMinimap(slam, ai);
  }

  _drawMinimap(slam, ai) {
    const ctx = this.minimapCtx;
    const w = this.el.minimapCanvas.width;
    const cellPx = w / GRID_SIZE;

    ctx.fillStyle = '#090d14';
    ctx.fillRect(0, 0, w, w);

    for (let r = 0; r < GRID_SIZE; r++) {
      for (let c = 0; c < GRID_SIZE; c++) {
        const s = slam.map[r][c];
        if (s === MAP_STATE.UNKNOWN) continue;
        if (s === MAP_STATE.WALL) ctx.fillStyle = '#475569';
        else if (s === MAP_STATE.GOAL) ctx.fillStyle = '#a855f7';
        else if (s === MAP_STATE.NOGO) ctx.fillStyle = '#ef4444';
        else if (s === MAP_STATE.CLEANED) ctx.fillStyle = '#14b8a6';
        else if (s === MAP_STATE.CARPET) ctx.fillStyle = '#334155';
        else ctx.fillStyle = '#1e293b';
        ctx.fillRect(c * cellPx, r * cellPx, Math.ceil(cellPx), Math.ceil(cellPx));
      }
    }

    // Robot dot
    ctx.fillStyle = '#f8fafc';
    ctx.beginPath();
    ctx.arc((ai.c + 0.5) * cellPx, (ai.r + 0.5) * cellPx, 3.2, 0, Math.PI * 2);
    ctx.fill();
  }
}
