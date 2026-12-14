/**
 * Automated One-Click SWARM RESCUE CHALLENGE Orchestrator.
 * Sequence:
 * 1. Cooperative exploration & shared mapping
 * 2. Survivor detection & auction task allocation
 * 3. Dynamic hazard obstacle injection & collision avoidance
 * 4. Simulated robot failure & automatic task reassignment
 * 5. Full rescue completion & Mission Analytics Report
 */
export class SwarmRescueChallenge {
  constructor(world, swarm, onComplete) {
    this.world = world;
    this.swarm = swarm;
    this.onComplete = onComplete;

    this.active = false;
    this.stageLabel = '';
    this._fired = new Set();
  }

  start() {
    this.active = true;
    this._fired.clear();
    this.stageLabel = 'Stage 1: Cooperative Sector Exploration & Shared Mapping';
    this.swarm._logEvent('SUCCESS', 'SWARM RESCUE CHALLENGE initiated — 5 robots deployed!');
  }

  stop() {
    this.active = false;
    this.stageLabel = '';
  }

  update() {
    if (!this.active) return;

    const stats = this.swarm.getAnalytics();
    const t = stats.elapsed;

    // Stage 2: First survivor detected
    if (!this._fired.has('survivor') && stats.detectedCount > 0) {
      this._fired.add('survivor');
      this.stageLabel = 'Stage 2: Survivors Detected — Cooperative Task Auction Active';
    }

    // Stage 3: Inject dynamic hazard near an active robot at ~7.5s
    if (!this._fired.has('obstacle') && t >= 7.5) {
      this._fired.add('obstacle');
      this.stageLabel = 'Stage 3: Dynamic Hazard Injected — Real-Time Avoidance & Replanning';
      const target = this.swarm.robots.find((r) => r.state !== 'FAILED' && r.path?.length > r.pathIdx + 1);
      if (target) {
        const ahead = target.path[Math.min(target.path.length - 1, target.pathIdx + 1)];
        this.world.addDynamicObstacle(ahead.r, ahead.c, 0, 1);
        this.swarm._logEvent('WARN', `Challenge: Unexpected dynamic hazard spawned ahead of ${target.id}!`);
      } else {
        this.world.addDynamicObstacle();
      }
    }

    // Stage 4: Simulate robot failure at ~13.0s -> automatic task reassignment
    if (!this._fired.has('failure') && t >= 13.0) {
      this._fired.add('failure');
      this.stageLabel = 'Stage 4: Robot Failure Simulated — Automatic Swarm Task Reassignment';
      this.swarm.failRobot();
    }

    // Stage 5: All survivors rescued
    if (stats.rescuedCount >= stats.totalSurvivors && !this._fired.has('done')) {
      this._fired.add('done');
      this.active = false;
      this.stageLabel = 'Stage 5: All Survivors Rescued — Mission Complete!';
      this.swarm._logEvent('SUCCESS', 'SWARM RESCUE CHALLENGE COMPLETE: All survivors evacuated!');
      if (this.onComplete) this.onComplete(stats);
    }
  }
}
