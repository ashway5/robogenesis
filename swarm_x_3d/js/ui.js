/**
 * Control Center HUD, Fleet Cards, Task Allocation, Comm Monitor,
 * Event Timeline, and Live Sparkline Chart Renderer.
 */

export class DashboardUI {
  constructor() {
    this.el = {
      hudExplored: document.getElementById('hud-explored'),
      hudRescued: document.getElementById('hud-rescued'),
      hudFleet: document.getElementById('hud-fleet'),
      hudFps: document.getElementById('hud-fps'),
      challengeBanner: document.getElementById('challenge-banner'),
      challengeStageText: document.getElementById('challenge-stage-text'),
      fleetCards: document.getElementById('fleet-cards'),
      taskList: document.getElementById('task-list'),
      commCount: document.getElementById('comm-count'),
      commLog: document.getElementById('comm-log'),
      eventTimeline: document.getElementById('event-timeline'),
      mCov: document.getElementById('m-cov'),
      mSurv: document.getElementById('m-surv'),
      mBat: document.getElementById('m-bat'),
      mReas: document.getElementById('m-reas'),
      mAvoid: document.getElementById('m-avoid'),
      mDist: document.getElementById('m-dist'),
      chartCanvas: document.getElementById('analytics-chart'),
      dialog: document.getElementById('report-dialog'),
      dialogTitle: document.getElementById('dialog-title'),
      dialogBody: document.getElementById('dialog-body'),
    };
    this.chartCtx = this.el.chartCanvas.getContext('2d');
    this.coverageHistory = [];
    this._lastChartPush = 0;
    this._lastEventSig = '';
    this._lastCommSig = '';
  }

  resetHistory() {
    this.coverageHistory = [];
    this._lastChartPush = 0;
  }

  update(swarm, challenge, fps, onFocusRobot) {
    const stats = swarm.getAnalytics();

    // Top HUD
    this.el.hudExplored.textContent = `${stats.exploredPct.toFixed(1)}%`;
    this.el.hudRescued.textContent = `${stats.rescuedCount} / ${stats.totalSurvivors}`;
    this.el.hudFleet.textContent = `${stats.activeCount} / ${stats.totalRobots}`;
    this.el.hudFps.textContent = `${Math.round(fps)}`;

    if (challenge.active || challenge.stageLabel) {
      this.el.challengeBanner.hidden = false;
      this.el.challengeStageText.textContent = challenge.stageLabel;
    } else {
      this.el.challengeBanner.hidden = true;
    }

    // Performance Metrics
    this.el.mCov.textContent = `${stats.exploredPct.toFixed(1)}%`;
    this.el.mSurv.textContent = `${stats.rescuedCount} / ${stats.totalSurvivors}`;
    this.el.mBat.textContent = `${stats.avgBattery.toFixed(0)}%`;
    this.el.mReas.textContent = `${stats.reassignmentsCount}`;
    this.el.mAvoid.textContent = `${stats.avoidancesCount}`;
    this.el.mDist.textContent = `${stats.totalDistance.toFixed(1)} m`;

    // Fleet Cards
    this._renderFleetCards(swarm.robots, onFocusRobot);

    // Task Allocation Panel
    this._renderTasks(swarm.robots, swarm.world.survivors);

    // Communication Log
    this.el.commCount.textContent = `${stats.commPackets} pkts`;
    const commSig = swarm.commLogs[0] ? `${stats.commPackets}:${swarm.commLogs[0].time}` : '0';
    if (commSig !== this._lastCommSig) {
      this._lastCommSig = commSig;
      this.el.commLog.innerHTML = '';
      for (const c of swarm.commLogs.slice(0, 12)) {
        const li = document.createElement('li');
        li.className = 'lvl-TASK';
        li.textContent = `[${c.time}] ${c.fromId} → ${c.toLabel}: ${c.msg}`;
        this.el.commLog.appendChild(li);
      }
    }

    // Event Timeline
    const evSig = swarm.events[0] ? `${swarm.events.length}:${swarm.events[0].time}:${swarm.events[0].message}` : '0';
    if (evSig !== this._lastEventSig) {
      this._lastEventSig = evSig;
      this.el.eventTimeline.innerHTML = '';
      for (const ev of swarm.events.slice(0, 18)) {
        const li = document.createElement('li');
        li.className = `lvl-${ev.level}`;
        li.textContent = `[${ev.time}] [${ev.level}] ${ev.message}`;
        this.el.eventTimeline.appendChild(li);
      }
    }

    // Live Coverage Sparkline
    if (stats.elapsed - this._lastChartPush >= 0.6 || this.coverageHistory.length === 0) {
      this._lastChartPush = stats.elapsed;
      this.coverageHistory.push(stats.exploredPct);
      if (this.coverageHistory.length > 60) this.coverageHistory.shift();
      this._drawSparkline();
    }
  }

  _renderFleetCards(robots, onFocusRobot) {
    // Rebuild cleanly only if missing, else update in place for zero DOM churn
    if (this.el.fleetCards.children.length !== robots.length) {
      this.el.fleetCards.innerHTML = '';
      for (const r of robots) {
        const card = document.createElement('div');
        card.className = 'robot-card';
        card.dataset.robotId = r.id;
        card.innerHTML = `
          <div class="robot-card-top">
            <span class="robot-id-wrap">
              <span class="dot" style="background:${r.colorCss}"></span>
              <span>${r.name}</span>
            </span>
            <span class="robot-state">${r.state}</span>
          </div>
          <div class="robot-task">${r.taskLabel}</div>
          <div class="bat-bar-row">
            <div class="bat-track"><div class="bat-fill" style="width:100%;background:#00e676"></div></div>
            <span class="bat-pct">100%</span>
          </div>
        `;
        card.addEventListener('click', () => onFocusRobot(r.id));
        this.el.fleetCards.appendChild(card);
      }
    }

    for (let i = 0; i < robots.length; i++) {
      const r = robots[i];
      const card = this.el.fleetCards.children[i];
      card.classList.toggle('failed', r.state === 'FAILED');
      card.querySelector('.robot-state').textContent = r.state;
      card.querySelector('.robot-task').textContent = `${r.role} • ${r.taskLabel}`;
      const fill = card.querySelector('.bat-fill');
      fill.style.width = `${r.battery.toFixed(0)}%`;
      fill.style.background =
        r.battery > 50 ? '#00e676' : r.battery > 25 ? '#ffb300' : '#ff3d71';
      card.querySelector('.bat-pct').textContent = `${r.battery.toFixed(0)}%`;
    }
  }

  _renderTasks(robots, survivors) {
    this.el.taskList.innerHTML = '';
    for (const r of robots) {
      const li = document.createElement('li');
      li.className = r.state === 'FAILED' ? 'lvl-FAULT' : 'lvl-TASK';
      li.textContent = `${r.id}: ${r.taskLabel}`;
      this.el.taskList.appendChild(li);
    }
    const rescued = survivors.filter((s) => s.rescued).length;
    const detected = survivors.filter((s) => s.detected && !s.rescued).length;
    const summary = document.createElement('li');
    summary.className = 'lvl-SUCCESS';
    summary.textContent = `Survivors: ${rescued} rescued, ${detected} active, ${survivors.length - rescued - detected} hidden`;
    this.el.taskList.appendChild(summary);
  }

  _drawSparkline() {
    const ctx = this.chartCtx;
    const w = this.el.chartCanvas.width;
    const h = this.el.chartCanvas.height;
    ctx.clearRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(32, 59, 100, 0.5)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, h / 2);
    ctx.lineTo(w, h / 2);
    ctx.stroke();

    if (this.coverageHistory.length < 2) return;
    ctx.strokeStyle = '#00e5ff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    this.coverageHistory.forEach((val, idx) => {
      const x = (idx / Math.max(1, this.coverageHistory.length - 1)) * (w - 8) + 4;
      const y = h - 6 - (Math.min(100, val) / 100) * (h - 12);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    ctx.fillStyle = '#92acce';
    ctx.font = '10px Consolas, monospace';
    ctx.fillText('Exploration Coverage Over Time (%)', 6, 12);
  }

  showSystemBrief() {
    this.el.dialogTitle.textContent = 'SWARM-X 3D — System Architecture & Controls';
    this.el.dialogBody.innerHTML = `
      <p><strong>Integrated-Graphics Optimization:</strong> Procedural low-poly robot &amp; terrain meshes using Three.js <code>InstancedMesh</code>, real-time shadow maps disabled, and pixel ratio capped at <code>1.5</code>.</p>
      <ul>
        <li><strong>5 Autonomous Robots (R1–R5):</strong> Unique chassis silhouettes, rotating wheels, stereo sensors, spinning LiDAR turrets, ID plates, dorsal battery bars, and detection rings.</li>
        <li><strong>Cooperative Intelligence:</strong> Shared occupancy grid, frontier sector deconfliction, A* pathfinding, market-based survivor rescue auction, dynamic hazard avoidance, and autonomous charging.</li>
        <li><strong>Failure &amp; Reassignment:</strong> Click <em>Simulate Robot Failure</em> or launch the <em>SWARM RESCUE CHALLENGE</em> to watch the swarm reclaim orphaned tasks and redistribute coverage automatically.</li>
      </ul>
    `;
    this.el.dialog.showModal();
  }

  showMissionReport(stats) {
    this.el.dialogTitle.textContent = 'SWARM RESCUE CHALLENGE — MISSION COMPLETE';
    this.el.dialogBody.innerHTML = `
      <p>All <strong>${stats.rescuedCount} / ${stats.totalSurvivors}</strong> survivors have been detected and evacuated safely to Rescue Zones.</p>
      <ul>
        <li><strong>Elapsed Simulation Time:</strong> ${stats.elapsed.toFixed(1)} s</li>
        <li><strong>Map Exploration Coverage:</strong> ${stats.exploredPct.toFixed(1)}%</li>
        <li><strong>Active Healthy Robots:</strong> ${stats.activeCount} / ${stats.totalRobots}</li>
        <li><strong>Automatic Task Reassignments:</strong> ${stats.reassignmentsCount}</li>
        <li><strong>Dynamic Obstacle Avoidances:</strong> ${stats.avoidancesCount}</li>
        <li><strong>Swarm Sync Packets Exchanged:</strong> ${stats.commPackets}</li>
      </ul>
    `;
    this.el.dialog.showModal();
  }
}
