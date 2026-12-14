"""
NEUROPATH AI — Application Entry Point.
Supports launching the full interactive Pygame dashboard, running headless
benchmarks (--benchmark), or running the Impossible Maze Challenge (--challenge).
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

# Ensure project root is importable whether run as `python main.py` or `python -m neuropath_ai.main`
PACKAGE_ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = PACKAGE_ROOT.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from neuropath_ai.analytics.benchmarks import BenchmarkSuite
from neuropath_ai.analytics.visualization import render_benchmark_charts_png
from neuropath_ai.config import SimulationConfig
from neuropath_ai.simulation_controller import SimulationController


def run_cli_benchmark() -> int:
    print("Running NEUROPATH AI Reproducible Benchmark Suite...")
    report = BenchmarkSuite.run_full_benchmark()
    out_png = PACKAGE_ROOT / "assets" / "benchmark_report.png"
    render_benchmark_charts_png(report, output_path=out_png)

    print(f"\nSeeds tested: {report.seeds}")
    print(f"{'Algorithm':<22} {'Goal%':>7} {'PathLen':>9} {'Time':>7} {'Nodes':>9} {'Replans':>9} {'Col':>6} {'NearCol':>9} {'Energy':>8}")
    print("-" * 92)
    for agg in report.aggregates:
        print(
            f"{agg.algorithm:<22} {agg.goal_completion_rate:>6.1f}% "
            f"{agg.avg_path_length:>9.2f} {agg.avg_travel_time:>7.1f} "
            f"{agg.avg_nodes_explored:>9.1f} {agg.avg_replans:>9.2f} "
            f"{agg.avg_collisions:>6.2f} {agg.avg_near_collisions:>9.2f} {agg.avg_energy:>8.2f}"
        )

    print("\nExperience-Based Learning Progression (Seed 77, 5 Trials):")
    for t in report.learning_curve:
        print(
            f"  Trial {t.trial_id}: reached={t.goal_reached} len={t.path_length} "
            f"col={t.collisions} near={t.near_collisions} energy={t.energy_consumed:.2f}"
        )
    print(f"\nChart saved to: {out_png}")
    return 0


def run_cli_challenge() -> int:
    print("Running THE IMPOSSIBLE MAZE CHALLENGE (Headless Verification)...")
    ctrl = SimulationController()
    ctrl.start_impossible_challenge()
    for _ in range(250):
        ctrl.step_simulation()
        if not ctrl.running:
            break
    m = ctrl.get_metrics()
    pred_s = f"{m.prediction_accuracy:.1f}%" if m.prediction_accuracy is not None else "N/A"
    rec_s = f"{m.recovery_success_rate:.1f}%" if m.recovery_success_rate is not None else "N/A"
    print(f"Final State: {ctrl.robot.state.value}")
    print(
        f"Path={m.path_length} | Time={m.travel_time_steps} | Nodes={m.nodes_explored} | "
        f"Replans={m.replans} | Col={m.collisions} | NearCol={m.near_collisions} | "
        f"Energy={m.energy_consumed:.2f} | PredAcc={pred_s} | RecRate={rec_s}"
    )
    for entry in ctrl.logs:
        print(f"  [T{entry.tick:03d}] {entry.level:<7} {entry.message}")
    return 0 if ctrl.robot.state.value == "MISSION COMPLETE" else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="NEUROPATH AI Autonomous Robotics Simulation")
    parser.add_argument("--benchmark", action="store_true", help="Run headless scientific benchmarks and export chart.")
    parser.add_argument("--challenge", action="store_true", help="Run Impossible Maze Challenge headlessly.")
    parser.add_argument("--seed", type=int, default=42, help="Initial random seed for maze generation.")
    args = parser.parse_args()

    if args.benchmark:
        return run_cli_benchmark()
    if args.challenge:
        return run_cli_challenge()

    from neuropath_ai.interface.dashboard import NeuroPathDashboard

    cfg = SimulationConfig(seed=args.seed)
    controller = SimulationController(cfg)
    app = NeuroPathDashboard(controller)
    app.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
