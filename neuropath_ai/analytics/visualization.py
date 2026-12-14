"""
Scientific Matplotlib Visualization Generator for NEUROPATH AI.
Produces high-contrast dark-navy charts for algorithm comparison and
experience-based learning curves, both as PNG reports and Pygame-ready images.
"""
from __future__ import annotations

import io
from pathlib import Path
from typing import List, Optional

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from neuropath_ai.analytics.benchmarks import AlgorithmAggregate, BenchmarkReport
from neuropath_ai.intelligence.experience_memory import TrialSummary

BG_DARK = "#070D19"
PANEL_DARK = "#0C1628"
TEXT_LIGHT = "#E8F2FF"
TEXT_MUTED = "#92ACCE"
CYAN = "#00E5FF"
BLUE = "#2979FF"
GREEN = "#00E676"
AMBER = "#FFB300"
RED = "#FF3D71"
PURPLE = "#B388FF"


def _style_axis(ax: plt.Axes) -> None:
    ax.set_facecolor(PANEL_DARK)
    ax.tick_params(colors=TEXT_MUTED, labelsize=8)
    for spine in ax.spines.values():
        spine.set_color("#233E66")
    ax.grid(True, linestyle="--", alpha=0.2, color="#4A6B9C")


def render_benchmark_charts_png(
    report: BenchmarkReport,
    output_path: Optional[Path] = None,
) -> bytes:
    """
    Render a 2x2 scientific benchmark figure comparing BFS, Dijkstra, A*,
    and NeuroPath Adaptive + Experience Learning progression.
    Returns PNG bytes (and optionally saves to `output_path`).
    """
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.2), dpi=115)
    fig.patch.set_facecolor(BG_DARK)

    aggs: List[AlgorithmAggregate] = report.aggregates
    names = [a.algorithm.replace("NeuroPath ", "NP\n") for a in aggs]
    colors = [TEXT_MUTED, PURPLE, BLUE, CYAN][: len(aggs)]

    # 1. Collisions + Near-Collisions
    ax1 = axes[0, 0]
    _style_axis(ax1)
    x = range(len(aggs))
    collisions = [a.avg_collisions for a in aggs]
    nears = [a.avg_near_collisions for a in aggs]
    ax1.bar(x, collisions, width=0.45, color=RED, label="Collisions")
    ax1.bar(x, nears, width=0.45, bottom=collisions, color=AMBER, alpha=0.85, label="Near-Collisions")
    ax1.set_xticks(list(x))
    ax1.set_xticklabels(names, color=TEXT_LIGHT, fontsize=8)
    ax1.set_title("Safety: Avg Collisions & Near-Collisions", color=TEXT_LIGHT, fontsize=9.5, pad=8)
    ax1.legend(facecolor=PANEL_DARK, edgecolor="#233E66", labelcolor=TEXT_LIGHT, fontsize=7.5)

    # 2. Energy & Path Length
    ax2 = axes[0, 1]
    _style_axis(ax2)
    energies = [a.avg_energy for a in aggs]
    bars = ax2.bar(x, energies, width=0.5, color=colors)
    ax2.set_xticks(list(x))
    ax2.set_xticklabels(names, color=TEXT_LIGHT, fontsize=8)
    ax2.set_title("Avg Energy Consumed (Units)", color=TEXT_LIGHT, fontsize=9.5, pad=8)
    for b, val in zip(bars, energies):
        ax2.text(b.get_x() + b.get_width() / 2, val + 0.3, f"{val:.1f}", ha="center", color=TEXT_LIGHT, fontsize=7.5)

    # 3. Nodes Explored & Path Length
    ax3 = axes[1, 0]
    _style_axis(ax3)
    nodes = [a.avg_nodes_explored for a in aggs]
    bars3 = ax3.bar(x, nodes, width=0.5, color=colors)
    ax3.set_xticks(list(x))
    ax3.set_xticklabels(names, color=TEXT_LIGHT, fontsize=8)
    ax3.set_title("Search Effort: Avg Nodes Explored", color=TEXT_LIGHT, fontsize=9.5, pad=8)
    for b, val in zip(bars3, nodes):
        ax3.text(b.get_x() + b.get_width() / 2, val + 2.0, f"{val:.0f}", ha="center", color=TEXT_LIGHT, fontsize=7.5)

    # 4. Experience-Based Learning Curve
    ax4 = axes[1, 1]
    _style_axis(ax4)
    curve: List[TrialSummary] = report.learning_curve
    if curve:
        trials = [t.trial_id for t in curve]
        risk_events = [t.collisions + t.near_collisions for t in curve]
        energy_t = [t.energy_consumed for t in curve]
        ax4.plot(trials, risk_events, marker="o", color=RED, linewidth=2.0, label="Risk Events (Col+Near)")
        ax4_twin = ax4.twinx()
        ax4_twin.plot(trials, energy_t, marker="s", color=CYAN, linewidth=2.0, linestyle="--", label="Energy")
        ax4_twin.tick_params(colors=CYAN, labelsize=8)
        ax4_twin.spines["right"].set_color("#233E66")
        ax4.set_xticks(trials)
        ax4.set_xlabel("Repeated Trial #", color=TEXT_MUTED, fontsize=8)
        ax4.set_title("Experience Learning Curve (Trials 1-5)", color=TEXT_LIGHT, fontsize=9.5, pad=8)
        lines1, labels1 = ax4.get_legend_handles_labels()
        lines2, labels2 = ax4_twin.get_legend_handles_labels()
        ax4.legend(lines1 + lines2, labels1 + labels2, facecolor=PANEL_DARK, edgecolor="#233E66", labelcolor=TEXT_LIGHT, fontsize=7.2)
    else:
        ax4.text(0.5, 0.5, "No learning trials yet", ha="center", va="center", color=TEXT_MUTED)

    fig.suptitle(
        f"NEUROPATH AI — Empirical Benchmark Report (Seeds: {report.seeds})",
        color=CYAN,
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.94])

    buf = io.BytesIO()
    fig.savefig(buf, format="png", facecolor=BG_DARK)
    plt.close(fig)
    png_bytes = buf.getvalue()

    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_bytes(png_bytes)

    return png_bytes
