"""End-to-end integration tests: full missions, Impossible Maze Challenge, and Benchmarks."""
from neuropath_ai.analytics.benchmarks import BenchmarkSuite, run_single_mission
from neuropath_ai.analytics.visualization import render_benchmark_charts_png
from neuropath_ai.config import PlannerAlgorithm, RobotState, SimulationConfig
from neuropath_ai.simulation_controller import SimulationController


def test_end_to_end_mission_all_algorithms():
    for algo in (PlannerAlgorithm.BFS, PlannerAlgorithm.DIJKSTRA, PlannerAlgorithm.ASTAR, PlannerAlgorithm.ADAPTIVE):
        cfg = SimulationConfig(
            grid_rows=15,
            grid_cols=15,
            seed=42,
            num_dynamic_obstacles=2,
            partial_observability=True,
            algorithm=algo,
        )
        res = run_single_mission(cfg, max_steps=200)
        assert res.goal_reached, f"{algo.value} failed to reach goal on seed 42"
        assert res.path_length > 0


def test_impossible_maze_challenge_end_to_end():
    ctrl = SimulationController()
    ctrl.start_impossible_challenge()
    for _ in range(250):
        ctrl.step_simulation()
        if not ctrl.running:
            break

    assert ctrl.robot.state == RobotState.MISSION_COMPLETE
    assert ctrl.engine.replans_count >= 1
    assert ctrl.engine.recovery_manager.attempts >= 1
    assert ctrl.engine.recovery_manager.successes >= 1
    assert ctrl.show_final_report_banner


def test_benchmark_suite_and_chart_generation(tmp_path):
    report = BenchmarkSuite.run_full_benchmark(seeds=[42, 101], grid_size=15, num_obstacles=3)
    assert len(report.aggregates) == 4
    assert len(report.learning_curve) == 5
    out_file = tmp_path / "bench.png"
    png = render_benchmark_charts_png(report, output_path=out_file)
    assert len(png) > 1000
    assert out_file.exists()
