"""
NEUROPATH AI — Futuristic Robotics Research Dashboard (Pygame UI).
Provides Left Control Panel, Center Interactive Simulation Arena, Right Telemetry
& Explainable AI Panel, Bottom Event Timeline & Metrics, plus dedicated
Benchmarks/Charts and Architecture/Competition Presentation views.
"""
from __future__ import annotations

import io
import math
from typing import List, Optional, Tuple
import pygame

from neuropath_ai.config import CellState, PlannerAlgorithm, RobotState, THEME
from neuropath_ai.interface.controls import Button, Slider
from neuropath_ai.simulation_controller import SimulationController

Coord = Tuple[int, int]


class NeuroPathDashboard:
    """Interactive research dashboard and visualization frontend."""

    def __init__(self, controller: SimulationController) -> None:
        pygame.init()
        pygame.display.set_caption("NEUROPATH AI — Autonomous Predictive Robotic Navigation")
        self.ctrl = controller
        self.width = controller.config.window_width
        self.height = controller.config.window_height
        self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
        self.clock = pygame.time.Clock()

        # Typography
        self.font_title = pygame.font.SysFont("segoeui", 20, bold=True)
        self.font_h2 = pygame.font.SysFont("segoeui", 14, bold=True)
        self.font_body = pygame.font.SysFont("segoeui", 12)
        self.font_small = pygame.font.SysFont("consolas", 11)
        self.font_mono = pygame.font.SysFont("consolas", 12, bold=True)

        # Navigation & interactive modes
        self.active_tab: str = "SIM"  # "SIM", "BENCH", "ARCH"
        self.grid_pick_mode: Optional[str] = None  # "STATIC", "DYNAMIC", "GOAL"
        self.show_intro_modal: bool = True
        self._step_accumulator: float = 0.0
        self._anim_time: float = 0.0

        # Cached chart surface
        self._cached_chart_bytes: Optional[bytes] = None
        self._cached_chart_surf: Optional[pygame.Surface] = None

        # Layout regions (populated in _build_layout)
        self.maze_rect = pygame.Rect(0, 0, 100, 100)
        self.cell_size: int = 24
        self.grid_origin: Tuple[int, int] = (0, 0)

        self.top_buttons: List[Button] = []
        self.left_buttons: List[Button] = []
        self.left_sliders: List[Slider] = []
        self.bench_buttons: List[Button] = []
        self.intro_close_btn: Optional[Button] = None
        self.banner_close_btn: Optional[Button] = None

        self._build_layout()

    def _build_layout(self) -> None:
        w, h = self.width, self.height
        header_h = 54
        bottom_h = 178
        left_w = 276
        right_w = 326

        # Center maze viewport
        center_x = left_w + 10
        center_w = max(320, w - left_w - right_w - 20)
        center_y = header_h + 8
        center_h = max(300, h - header_h - bottom_h - 14)
        self.maze_rect = pygame.Rect(center_x, center_y, center_w, center_h)

        # Top Bar Buttons
        self.top_buttons = [
            Button(
                pygame.Rect(w - 640, 10, 128, 34),
                "SIMULATION",
                lambda: self._set_tab("SIM"),
                accent=THEME["cyan"],
                active=(self.active_tab == "SIM"),
            ),
            Button(
                pygame.Rect(w - 504, 10, 146, 34),
                "BENCHMARKS",
                lambda: self._set_tab("BENCH"),
                accent=THEME["electric_blue"],
                active=(self.active_tab == "BENCH"),
            ),
            Button(
                pygame.Rect(w - 350, 10, 142, 34),
                "ARCHITECTURE",
                lambda: self._set_tab("ARCH"),
                accent=THEME["purple"],
                active=(self.active_tab == "ARCH"),
            ),
            Button(
                pygame.Rect(w - 200, 10, 188, 34),
                "IMPOSSIBLE CHALLENGE",
                self._launch_challenge,
                accent=THEME["warning_amber"],
                active=self.ctrl.impossible_challenge_active,
            ),
        ]

        # Left Panel Buttons (2 columns inside x=12..268)
        bx = 14
        bw_full = 250
        bw_half = 121
        y = header_h + 28
        gap = 31

        self.left_buttons = [
            Button(pygame.Rect(bx, y, bw_half, 26), "New Environment", self.ctrl.generate_new_environment, THEME["cyan"]),
            Button(pygame.Rect(bx + bw_half + 8, y, bw_half, 26), f"Grid: {self.ctrl.config.grid_rows}x{self.ctrl.config.grid_cols}", self._cycle_grid_size, THEME["electric_blue"]),
            Button(pygame.Rect(bx, y + gap, bw_half, 26), "Start Mission", self.ctrl.start_mission, THEME["safe_green"]),
            Button(pygame.Rect(bx + bw_half + 8, y + gap, bw_half, 26), "Resume" if self.ctrl.paused else "Pause", self.ctrl.toggle_pause, THEME["warning_amber"]),
            Button(pygame.Rect(bx, y + gap * 2, bw_half, 26), "Reset Mission", lambda: self.ctrl.reset_mission(True), THEME["text_secondary"]),
            Button(pygame.Rect(bx + bw_half + 8, y + gap * 2, bw_half, 26), f"Algo: {self._short_algo()}", self.ctrl.cycle_algorithm, THEME["cyan"]),
            Button(
                pygame.Rect(bx, y + gap * 3, bw_half, 26),
                "Add Static Obs",
                lambda: self._toggle_pick_or_auto("STATIC"),
                THEME["warning_amber"],
                active=(self.grid_pick_mode == "STATIC"),
            ),
            Button(
                pygame.Rect(bx + bw_half + 8, y + gap * 3, bw_half, 26),
                "Add Moving Obs",
                lambda: self._toggle_pick_or_auto("DYNAMIC"),
                THEME["danger_red"],
                active=(self.grid_pick_mode == "DYNAMIC"),
            ),
            Button(
                pygame.Rect(bx, y + gap * 4, bw_half, 26),
                "Change Dest",
                lambda: self._toggle_pick_or_auto("GOAL"),
                THEME["cyan"],
                active=(self.grid_pick_mode == "GOAL"),
            ),
            Button(
                pygame.Rect(bx + bw_half + 8, y + gap * 4, bw_half, 26),
                f"Fog: {'ON' if self.ctrl.config.partial_observability else 'OFF'}",
                self.ctrl.toggle_partial_observability,
                THEME["electric_blue"],
                active=self.ctrl.config.partial_observability,
            ),
            Button(pygame.Rect(bx, y + gap * 5 + 6, bw_half, 26), "Sensor Failure", self.ctrl.trigger_sensor_failure, THEME["danger_red"]),
            Button(pygame.Rect(bx + bw_half + 8, y + gap * 5 + 6, bw_half, 26), "Nav Failure", self.ctrl.trigger_navigation_failure, THEME["danger_red"]),
            Button(
                pygame.Rect(bx, y + gap * 6 + 6, bw_half, 26),
                f"Predict Vis: {'ON' if self.ctrl.show_predictions else 'OFF'}",
                self._toggle_predictions,
                THEME["warning_amber"],
                active=self.ctrl.show_predictions,
            ),
            Button(
                pygame.Rect(bx + bw_half + 8, y + gap * 6 + 6, bw_half, 26),
                f"Learning: {'ON' if self.ctrl.config.learning_enabled else 'OFF'}",
                self.ctrl.toggle_learning,
                THEME["safe_green"],
                active=self.ctrl.config.learning_enabled,
            ),
            Button(pygame.Rect(bx, y + gap * 7 + 6, bw_half, 26), "Reset Learning", self.ctrl.reset_learning_memory, THEME["text_secondary"]),
            Button(pygame.Rect(bx + bw_half + 8, y + gap * 7 + 6, bw_half, 26), "Run Benchmark", self._run_benchmark_and_switch, THEME["electric_blue"]),
        ]

        # Cost function weight sliders
        sy = y + gap * 8 + 38
        sgap = 36
        wts = self.ctrl.config.weights
        self.left_sliders = [
            Slider(pygame.Rect(bx + 4, sy, bw_full - 8, 14), "Weight: Distance", 0.2, 4.0, wts.distance, lambda v: setattr(wts, "distance", v), 0.1, THEME["cyan"]),
            Slider(pygame.Rect(bx + 4, sy + sgap, bw_full - 8, 14), "Weight: Collision Risk", 0.0, 10.0, wts.collision_risk, lambda v: setattr(wts, "collision_risk", v), 0.2, THEME["danger_red"]),
            Slider(pygame.Rect(bx + 4, sy + sgap * 2, bw_full - 8, 14), "Weight: Turn Penalty", 0.0, 3.0, wts.turns, lambda v: setattr(wts, "turns", v), 0.05, THEME["purple"]),
            Slider(pygame.Rect(bx + 4, sy + sgap * 3, bw_full - 8, 14), "Weight: Energy", 0.0, 3.0, wts.energy, lambda v: setattr(wts, "energy", v), 0.1, THEME["safe_green"]),
            Slider(pygame.Rect(bx + 4, sy + sgap * 4, bw_full - 8, 14), "Weight: Uncertainty", 0.0, 4.0, wts.unknown_uncertainty, lambda v: setattr(wts, "unknown_uncertainty", v), 0.1, THEME["warning_amber"]),
        ]

        # Benchmark tab buttons
        self.bench_buttons = [
            Button(pygame.Rect(24, header_h + 16, 260, 32), "Run Multi-Seed Benchmark", self.ctrl.run_benchmark_async, THEME["cyan"]),
            Button(pygame.Rect(298, header_h + 16, 210, 32), "Back to Live Simulation", lambda: self._set_tab("SIM"), THEME["electric_blue"]),
        ]

        self.intro_close_btn = Button(
            pygame.Rect(w // 2 - 110, h // 2 + 195, 220, 38),
            "ENTER COMMAND CENTER",
            lambda: setattr(self, "show_intro_modal", False),
            THEME["cyan"],
            active=True,
        )
        self.banner_close_btn = Button(
            pygame.Rect(self.maze_rect.right - 98, self.maze_rect.y + 12, 86, 24),
            "DISMISS",
            lambda: setattr(self.ctrl, "show_final_report_banner", False),
            THEME["cyan"],
        )

    def _short_algo(self) -> str:
        a = self.ctrl.config.algorithm
        if a == PlannerAlgorithm.ADAPTIVE:
            return "Adaptive"
        return a.value

    def _set_tab(self, tab: str) -> None:
        self.active_tab = tab
        self.show_intro_modal = False
        self._build_layout()

    def _launch_challenge(self) -> None:
        self.active_tab = "SIM"
        self.show_intro_modal = False
        self.grid_pick_mode = None
        self.ctrl.start_impossible_challenge()
        self._build_layout()

    def _cycle_grid_size(self) -> None:
        sizes = [15, 21, 25]
        cur = self.ctrl.config.grid_rows
        nxt = sizes[(sizes.index(cur) + 1) % len(sizes)] if cur in sizes else 21
        self.ctrl.config.grid_rows = nxt
        self.ctrl.config.grid_cols = nxt
        self.ctrl.generate_new_environment(increment_seed=False)
        self._build_layout()

    def _toggle_predictions(self) -> None:
        self.ctrl.show_predictions = not self.ctrl.show_predictions
        self._build_layout()

    def _run_benchmark_and_switch(self) -> None:
        self.ctrl.run_benchmark_async()
        self._set_tab("BENCH")

    def _toggle_pick_or_auto(self, mode: str) -> None:
        """
        First click enters interactive cell-pick mode; clicking the same button
        again executes an immediate smart placement so 1-click testing works too.
        """
        if self.grid_pick_mode == mode:
            if mode == "STATIC":
                self.ctrl.add_static_obstacle(None)
            elif mode == "DYNAMIC":
                self.ctrl.add_moving_obstacle(None)
            elif mode == "GOAL":
                # Pick alternate open corner if user double-clicks Change Dest
                alt = (1, self.ctrl.env.cols - 2) if self.ctrl.env.goal != (1, self.ctrl.env.cols - 2) else (self.ctrl.env.rows - 2, self.ctrl.env.cols - 2)
                self.ctrl.set_destination(alt)
            self.grid_pick_mode = None
        else:
            self.grid_pick_mode = mode
        self._build_layout()

    def run(self) -> None:
        """Main non-blocking 60 FPS event & render loop."""
        running = True
        while running:
            dt = self.clock.tick(self.ctrl.config.fps) / 1000.0
            self._anim_time += dt

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                    break
                if event.type == pygame.VIDEORESIZE:
                    self.width = max(1200, event.w)
                    self.height = max(760, event.h)
                    self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
                    self._build_layout()
                self._handle_event(event)

            # Logical simulation step timer
            if self.ctrl.running and not self.ctrl.paused:
                self._step_accumulator += dt
                interval = self.ctrl.config.robot_step_interval
                if self._step_accumulator >= interval:
                    self._step_accumulator -= interval
                    self.ctrl.step_simulation()

            # Smooth visual interpolation
            self.ctrl.robot.update_animation(dt)

            self._refresh_dynamic_labels()
            self._draw()
            pygame.display.flip()

        pygame.quit()

    def _handle_event(self, event: pygame.event.Event) -> None:
        if self.show_intro_modal and self.intro_close_btn:
            if self.intro_close_btn.handle_event(event):
                return
            if event.type == pygame.KEYDOWN and event.key in (pygame.K_RETURN, pygame.K_SPACE, pygame.K_ESCAPE):
                self.show_intro_modal = False
                return

        for btn in self.top_buttons:
            if btn.handle_event(event):
                return

        if self.active_tab == "SIM":
            if self.ctrl.show_final_report_banner and self.banner_close_btn:
                if self.banner_close_btn.handle_event(event):
                    return

            for btn in self.left_buttons:
                if btn.handle_event(event):
                    return
            for sld in self.left_sliders:
                if sld.handle_event(event):
                    return

            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if self.maze_rect.collidepoint(event.pos) and self.grid_pick_mode:
                    cell = self._pixel_to_cell(event.pos)
                    if cell is not None:
                        if self.grid_pick_mode == "STATIC":
                            self.ctrl.add_static_obstacle(cell)
                        elif self.grid_pick_mode == "DYNAMIC":
                            self.ctrl.add_moving_obstacle(cell)
                        elif self.grid_pick_mode == "GOAL":
                            self.ctrl.set_destination(cell)
                        self.grid_pick_mode = None
                        self._build_layout()
        elif self.active_tab == "BENCH":
            for btn in self.bench_buttons:
                if btn.handle_event(event):
                    return

    def _refresh_dynamic_labels(self) -> None:
        # Keep dynamic toggle labels synchronized without rebuilding layout every frame
        if len(self.left_buttons) >= 16:
            self.left_buttons[3].label = "Resume" if self.ctrl.paused else "Pause"
            self.left_buttons[5].label = f"Algo: {self._short_algo()}"
            self.left_buttons[9].label = f"Fog: {'ON' if self.ctrl.config.partial_observability else 'OFF'}"
            self.left_buttons[9].active = self.ctrl.config.partial_observability
            self.left_buttons[12].label = f"Predict Vis: {'ON' if self.ctrl.show_predictions else 'OFF'}"
            self.left_buttons[12].active = self.ctrl.show_predictions
            self.left_buttons[13].label = f"Learning: {'ON' if self.ctrl.config.learning_enabled else 'OFF'}"
            self.left_buttons[13].active = self.ctrl.config.learning_enabled
            self.left_buttons[15].label = "Benchmarking..." if self.ctrl.benchmark_running else "Run Benchmark"
        if len(self.top_buttons) >= 4:
            self.top_buttons[0].active = (self.active_tab == "SIM")
            self.top_buttons[1].active = (self.active_tab == "BENCH")
            self.top_buttons[2].active = (self.active_tab == "ARCH")
            self.top_buttons[3].active = self.ctrl.impossible_challenge_active

    def _pixel_to_cell(self, pos: Tuple[int, int]) -> Optional[Coord]:
        ox, oy = self.grid_origin
        cs = self.cell_size
        c = (pos[0] - ox) // cs
        r = (pos[1] - oy) // cs
        if 0 <= r < self.ctrl.env.rows and 0 <= c < self.ctrl.env.cols:
            return (int(r), int(c))
        return None

    # ---- Drawing Pipeline ----

    def _draw(self) -> None:
        self.screen.fill(THEME["bg_root"])
        self._draw_header()

        if self.active_tab == "SIM":
            self._draw_left_panel()
            self._draw_center_maze()
            self._draw_right_panel()
            self._draw_bottom_dock()
        elif self.active_tab == "BENCH":
            self._draw_benchmarks_view()
        else:
            self._draw_architecture_view()

        if self.show_intro_modal:
            self._draw_intro_modal()

    def _draw_panel_box(self, rect: pygame.Rect, title: Optional[str] = None, accent=THEME["border"]) -> None:
        pygame.draw.rect(self.screen, THEME["bg_panel"], rect, border_radius=8)
        pygame.draw.rect(self.screen, accent, rect, width=1, border_radius=8)
        if title:
            t_surf = self.font_h2.render(title, True, THEME["cyan"])
            self.screen.blit(t_surf, (rect.x + 12, rect.y + 8))
            pygame.draw.line(self.screen, THEME["border"], (rect.x + 10, rect.y + 28), (rect.right - 10, rect.y + 28), 1)

    def _draw_header(self) -> None:
        bar = pygame.Rect(0, 0, self.width, 54)
        pygame.draw.rect(self.screen, THEME["bg_panel"], bar)
        pygame.draw.line(self.screen, THEME["border"], (0, 53), (self.width, 53), 1)

        # Glowing emblem
        pygame.draw.circle(self.screen, THEME["cyan"], (26, 27), 10, 2)
        pygame.draw.circle(self.screen, THEME["electric_blue"], (26, 27), 5)

        title = self.font_title.render("NEUROPATH AI", True, THEME["text_primary"])
        sub = self.font_small.render(
            f"Seed:{self.ctrl.config.seed} | Tick:{self.ctrl.engine.tick:03d} | {self.ctrl.config.algorithm.value}",
            True,
            THEME["text_secondary"],
        )
        self.screen.blit(title, (46, 8))
        self.screen.blit(sub, (46, 32))

        if self.ctrl.impossible_challenge_active and self.ctrl.challenge_stage_label:
            badge = self.font_mono.render(self.ctrl.challenge_stage_label, True, THEME["warning_amber"])
            bx = max(310, (self.width - 660 - badge.get_width()) // 2 + 280)
            if bx + badge.get_width() < self.width - 650:
                self.screen.blit(badge, (bx, 20))

        for btn in self.top_buttons:
            btn.draw(self.screen, self.font_body)

    def _draw_left_panel(self) -> None:
        rect = pygame.Rect(8, 60, 264, self.height - 68)
        self._draw_panel_box(rect, "ENVIRONMENT & CONTROLS")

        for btn in self.left_buttons:
            btn.draw(self.screen, self.font_body)

        # Section label for weights
        wt_y = self.left_sliders[0].rect.y - 34
        lbl = self.font_small.render("MULTI-OBJECTIVE WEIGHTS", True, THEME["electric_blue"])
        self.screen.blit(lbl, (16, wt_y))
        for sld in self.left_sliders:
            sld.draw(self.screen, self.font_small)

        if self.grid_pick_mode:
            hint_rect = pygame.Rect(14, rect.bottom - 38, 250, 28)
            pygame.draw.rect(self.screen, (28, 45, 78), hint_rect, border_radius=5)
            pygame.draw.rect(self.screen, THEME["warning_amber"], hint_rect, 1, border_radius=5)
            htxt = self.font_small.render(f"Click maze to place {self.grid_pick_mode} (or re-click)", True, THEME["warning_amber"])
            self.screen.blit(htxt, (hint_rect.x + 6, hint_rect.y + 7))

    def _draw_center_maze(self) -> None:
        self._draw_panel_box(self.maze_rect, None, accent=THEME["border"])
        env = self.ctrl.env
        occ = self.ctrl.occupancy
        rows, cols = env.rows, env.cols

        pad = 14
        avail_w = self.maze_rect.width - pad * 2
        avail_h = self.maze_rect.height - pad * 2
        cs = max(12, min(avail_w // cols, avail_h // rows))
        self.cell_size = cs
        grid_w = cs * cols
        grid_h = cs * rows
        ox = self.maze_rect.x + (self.maze_rect.width - grid_w) // 2
        oy = self.maze_rect.y + (self.maze_rect.height - grid_h) // 2
        self.grid_origin = (ox, oy)

        # Draw cells
        exp_risk = self.ctrl.experience.combined_risk_grid()
        for r in range(rows):
            for c in range(cols):
                cell_rect = pygame.Rect(ox + c * cs, oy + r * cs, cs, cs)
                is_explored = bool(occ.explored[r, c]) or not self.ctrl.config.partial_observability
                belief_state = int(occ.belief[r, c])
                truth_state = int(env.grid[r, c])

                if not is_explored:
                    # Unknown fog-of-war region
                    pygame.draw.rect(self.screen, THEME["unknown"], cell_rect)
                    # Subtle grid dot
                    pygame.draw.rect(self.screen, (15, 25, 44), cell_rect, 1)
                else:
                    display_state = belief_state if self.ctrl.config.partial_observability else truth_state
                    if display_state == CellState.WALL:
                        pygame.draw.rect(self.screen, THEME["wall"], cell_rect)
                        pygame.draw.rect(self.screen, THEME["wall_edge"], cell_rect, 1)
                    elif display_state == CellState.HAZARD:
                        pygame.draw.rect(self.screen, THEME["hazard"], cell_rect)
                        pygame.draw.rect(self.screen, THEME["hazard_border"], cell_rect, 1)
                    else:
                        pygame.draw.rect(self.screen, THEME["explored"], cell_rect)
                        pygame.draw.rect(self.screen, (22, 38, 66), cell_rect, 1)

                # Learned Experience Danger Heatmap overlay
                if self.ctrl.config.learning_enabled and self.ctrl.show_learning_heatmap:
                    pen = float(exp_risk[r, c])
                    if pen > 0.25 and (is_explored or truth_state != CellState.WALL):
                        alpha = min(140, int(pen * 26))
                        overlay = pygame.Surface((cs, cs), pygame.SRCALPHA)
                        overlay.fill((255, 61, 113, alpha))
                        self.screen.blit(overlay, cell_rect.topleft)

        # Start & Goal markers
        sr, sc = env.start
        s_center = (ox + sc * cs + cs // 2, oy + sr * cs + cs // 2)
        pygame.draw.circle(self.screen, THEME["start"], s_center, max(4, cs // 4), 2)

        gr, gc = env.goal
        g_center = (ox + gc * cs + cs // 2, oy + gr * cs + cs // 2)
        pulse = 2 + int(2 * math.sin(self._anim_time * 4.5))
        pygame.draw.circle(self.screen, THEME["cyan"], g_center, max(5, cs // 3 + pulse), 2)
        pygame.draw.circle(self.screen, THEME["cyan"], g_center, max(3, cs // 5))

        # Alternative Route (dashed purple)
        alt_path = self.ctrl.engine.alternative_path
        if len(alt_path) >= 2:
            pts = [(ox + c * cs + cs // 2, oy + r * cs + cs // 2) for r, c in alt_path]
            for i in range(len(pts) - 1):
                if i % 2 == 0:
                    pygame.draw.line(self.screen, THEME["purple"], pts[i], pts[i + 1], 2)

        # Selected Active Planned Route (glowing cyan)
        plan_path = self.ctrl.engine.planned_path
        if len(plan_path) >= 2:
            pts = [(ox + c * cs + cs // 2, oy + r * cs + cs // 2) for r, c in plan_path]
            pygame.draw.lines(self.screen, THEME["cyan"], False, pts, 3)

        # Robot Travelled Actual Trail (electric blue)
        trail = self.ctrl.robot.trail
        if len(trail) >= 2:
            pts = [(ox + c * cs + cs // 2, oy + r * cs + cs // 2) for r, c in trail]
            pygame.draw.lines(self.screen, THEME["electric_blue"], False, pts, 2)

        # Predicted Obstacle Trajectories (distinct translucent amber/crimson envelopes)
        if self.ctrl.show_predictions:
            for obs_id, psteps in self.ctrl.engine.predictor.predictions.items():
                if not psteps:
                    continue
                pred_pts = []
                for p in psteps:
                    px = ox + p.pos[1] * cs + cs // 2
                    py = oy + p.pos[0] * cs + cs // 2
                    pred_pts.append((px, py))
                    rad = max(4, int(p.spread_radius * cs * 0.55))
                    alpha = max(35, int(130 * p.probability))
                    surf = pygame.Surface((rad * 2 + 4, rad * 2 + 4), pygame.SRCALPHA)
                    pygame.draw.circle(surf, (255, 179, 0, alpha), (rad + 2, rad + 2), rad)
                    pygame.draw.circle(surf, (255, 179, 0, min(220, alpha + 50)), (rad + 2, rad + 2), rad, 1)
                    self.screen.blit(surf, (px - rad - 2, py - rad - 2))
                if len(pred_pts) >= 2:
                    pygame.draw.lines(self.screen, THEME["warning_amber"], False, pred_pts, 1)

        # Actual Dynamic Obstacles (solid glowing diamond + velocity arrow)
        for obs in self.ctrl.obstacle_mgr.obstacles:
            # Show if within explored or sensor sight or partial_obs disabled
            visible = (not self.ctrl.config.partial_observability) or bool(occ.explored[obs.pos[0], obs.pos[1]])
            if not visible:
                continue
            cx = ox + obs.pos[1] * cs + cs // 2
            cy = oy + obs.pos[0] * cs + cs // 2
            r_sz = max(6, int(cs * 0.36))
            diamond = [(cx, cy - r_sz), (cx + r_sz, cy), (cx, cy + r_sz), (cx - r_sz, cy)]
            pygame.draw.polygon(self.screen, THEME["danger_red"], diamond)
            pygame.draw.polygon(self.screen, THEME["warning_amber"], diamond, 2)
            # Velocity vector indicator
            vr, vc = obs.velocity
            if (vr, vc) != (0, 0):
                pygame.draw.line(self.screen, THEME["text_primary"], (cx, cy), (cx + vc * (r_sz + 4), cy + vr * (r_sz + 4)), 2)

        # Robot Digital Twin
        self._draw_robot_twin(ox, oy, cs)

        # Legend strip at bottom of maze frame
        leg_y = self.maze_rect.bottom - 18
        legend_items = [
            (THEME["cyan"], "Selected Route"),
            (THEME["purple"], "Alternative Route"),
            (THEME["warning_amber"], "Predicted Trajectory"),
            (THEME["danger_red"], "Dynamic Obstacle"),
            (THEME["hazard_border"], "Hazard Zone"),
        ]
        lx = self.maze_rect.x + 14
        for col, name in legend_items:
            pygame.draw.circle(self.screen, col, (lx, leg_y + 6), 4)
            txt = self.font_small.render(name, True, THEME["text_secondary"])
            self.screen.blit(txt, (lx + 8, leg_y))
            lx += txt.get_width() + 22

        # Final Mission Report Banner for Impossible Challenge
        if self.ctrl.show_final_report_banner:
            self._draw_final_report_banner()

    def _draw_robot_twin(self, ox: int, oy: int, cs: int) -> None:
        robot = self.ctrl.robot
        rx = ox + robot.render_c * cs + cs / 2.0
        ry = oy + robot.render_r * cs + cs / 2.0

        # Sensor radius ring
        sensor_px = int(self.ctrl.config.sensor_range * cs)
        ring_col = THEME["danger_red"] if not self.ctrl.sensors.healthy else THEME["cyan"]
        ring_surf = pygame.Surface((sensor_px * 2 + 4, sensor_px * 2 + 4), pygame.SRCALPHA)
        pygame.draw.circle(ring_surf, (*ring_col, 36), (sensor_px + 2, sensor_px + 2), sensor_px, 1)
        self.screen.blit(ring_surf, (int(rx) - sensor_px - 2, int(ry) - sensor_px - 2))

        # LiDAR rays
        sr = self.ctrl.engine.last_sensor_reading
        if sr and sr.ray_endpoints:
            ray_col = (255, 61, 113, 85) if not sr.valid else (0, 229, 255, 55)
            ray_surf = pygame.Surface((self.maze_rect.width, self.maze_rect.height), pygame.SRCALPHA)
            for er, ec, hit in sr.ray_endpoints:
                ex = (ox + ec * cs + cs / 2.0) - self.maze_rect.x
                ey = (oy + er * cs + cs / 2.0) - self.maze_rect.y
                sx = rx - self.maze_rect.x
                sy = ry - self.maze_rect.y
                pygame.draw.line(ray_surf, ray_col, (sx, sy), (ex, ey), 1)
            self.screen.blit(ray_surf, self.maze_rect.topleft)

        # Localization uncertainty halo
        pe = self.ctrl.engine.last_pose_estimate
        if pe and pe.uncertainty_radius > 0.3:
            u_px = int(pe.uncertainty_radius * cs)
            pygame.draw.circle(self.screen, THEME["warning_amber"], (int(rx), int(ry)), u_px, 1)

        # Robot chassis + directional heading nose
        rad = max(7, int(cs * 0.38))
        body_col = THEME["danger_red"] if robot.state in (RobotState.FAULT_DETECTED, RobotState.MISSION_FAILED) else (
            THEME["warning_amber"] if robot.state in (RobotState.RECOVERING, RobotState.AVOIDING_OBSTACLE) else THEME["electric_blue"]
        )
        pygame.draw.circle(self.screen, body_col, (int(rx), int(ry)), rad)
        pygame.draw.circle(self.screen, THEME["cyan"], (int(rx), int(ry)), rad, 2)

        # Heading indicator
        ang = math.radians(robot.render_heading_deg)
        nx = rx + math.cos(ang) * (rad + 4)
        ny = ry - math.sin(ang) * (rad + 4)
        pygame.draw.line(self.screen, THEME["text_primary"], (rx, ry), (nx, ny), 3)
        pygame.draw.circle(self.screen, THEME["cyan"], (int(rx), int(ry)), max(3, rad // 3))

    def _draw_final_report_banner(self) -> None:
        m = self.ctrl.get_metrics()
        box = pygame.Rect(self.maze_rect.x + 16, self.maze_rect.y + 8, self.maze_rect.width - 32, 92)
        pygame.draw.rect(self.screen, (10, 22, 42), box, border_radius=8)
        pygame.draw.rect(self.screen, THEME["safe_green"], box, 2, border_radius=8)

        title = self.font_h2.render("IMPOSSIBLE MAZE CHALLENGE — MISSION REPORT", True, THEME["safe_green"])
        self.screen.blit(title, (box.x + 14, box.y + 10))
        line1 = self.font_body.render(
            f"Status: {self.ctrl.robot.state.value}  |  Path: {m.path_length} steps  |  Time: {m.travel_time_steps} ticks  |  Energy: {m.energy_consumed:.1f}",
            True,
            THEME["text_primary"],
        )
        line2 = self.font_body.render(
            f"Replans: {m.replans}  |  Collisions: {m.collisions}  |  Pred Acc: {m.prediction_accuracy or 0:.1f}%  |  Recovery Rate: {m.recovery_success_rate or 0:.1f}%",
            True,
            THEME["cyan"],
        )
        self.screen.blit(line1, (box.x + 14, box.y + 36))
        self.screen.blit(line2, (box.x + 14, box.y + 58))
        if self.banner_close_btn:
            self.banner_close_btn.rect = pygame.Rect(box.right - 96, box.y + 10, 84, 24)
            self.banner_close_btn.draw(self.screen, self.font_small)

    def _draw_right_panel(self) -> None:
        rx = self.width - 318
        rect = pygame.Rect(rx, 60, 310, self.height - 68)
        self._draw_panel_box(rect, "DIGITAL TWIN & AI TELEMETRY")

        robot = self.ctrl.robot
        engine = self.ctrl.engine
        y = rect.y + 38
        x = rect.x + 12
        pw = rect.width - 24

        # State badge
        st_col = (
            THEME["safe_green"]
            if robot.state in (RobotState.NAVIGATING, RobotState.EXPLORING, RobotState.MISSION_COMPLETE)
            else THEME["danger_red"]
            if robot.state in (RobotState.FAULT_DETECTED, RobotState.MISSION_FAILED)
            else THEME["warning_amber"]
        )
        badge = pygame.Rect(x, y, pw, 26)
        pygame.draw.rect(self.screen, THEME["bg_card"], badge, border_radius=5)
        pygame.draw.rect(self.screen, st_col, badge, 1, border_radius=5)
        st_txt = self.font_mono.render(f"STATE: {robot.state.value}", True, st_col)
        self.screen.blit(st_txt, (x + 10, y + 5))
        y += 34

        # Pose, Heading, Objective
        lines = [
            f"Pose: {robot.pos}   Heading: {robot.heading_deg:.0f} deg",
            f"Objective: {robot.objective[:34]}",
            f"Explored Map: {self.ctrl.occupancy.exploration_ratio()*100:.1f}%",
        ]
        for ln in lines:
            self.screen.blit(self.font_body.render(ln, True, THEME["text_primary"]), (x, y))
            y += 18

        # Battery Bar
        y += 4
        bat_lbl = self.font_small.render(f"BATTERY: {robot.battery:.1f}%  (Used: {robot.energy_consumed:.1f})", True, THEME["text_secondary"])
        self.screen.blit(bat_lbl, (x, y))
        y += 15
        bar_bg = pygame.Rect(x, y, pw, 10)
        pygame.draw.rect(self.screen, THEME["bg_card"], bar_bg, border_radius=4)
        bat_col = THEME["safe_green"] if robot.battery > 40 else (THEME["warning_amber"] if robot.battery > 15 else THEME["danger_red"])
        pygame.draw.rect(self.screen, bat_col, pygame.Rect(x, y, int(pw * (robot.battery / 100.0)), 10), border_radius=4)
        y += 20

        # AI Decision Explanation Card
        exp_box = pygame.Rect(x, y, pw, 152)
        pygame.draw.rect(self.screen, THEME["bg_card"], exp_box, border_radius=6)
        pygame.draw.rect(self.screen, THEME["border"], exp_box, 1, border_radius=6)
        self.screen.blit(self.font_h2.render("AI DECISION EXPLANATION", True, THEME["cyan"]), (x + 8, y + 6))
        self._draw_wrapped_text(robot.decision_explanation, x + 8, y + 28, pw - 16, self.font_small, THEME["text_primary"], max_lines=3)

        # Cost Breakdown Mini-Bars
        if engine.last_plan_result:
            bd = engine.last_plan_result.breakdown
            cost_items = [
                ("Dist", bd.distance_cost, THEME["cyan"]),
                ("Risk", bd.risk_cost, THEME["danger_red"]),
                ("Turn", bd.turn_cost, THEME["purple"]),
                ("Energy", bd.energy_cost, THEME["safe_green"]),
                ("Uncert", bd.uncertainty_cost, THEME["warning_amber"]),
                ("Exper", bd.experience_cost, THEME["electric_blue"]),
            ]
            cy = y + 76
            max_c = max(1.0, max(v for _, v, _ in cost_items))
            for idx, (cname, cval, ccol) in enumerate(cost_items):
                row_y = cy + (idx % 3) * 22
                col_x = x + 8 + (idx // 3) * (pw // 2)
                self.screen.blit(self.font_small.render(f"{cname}:{cval:.1f}", True, THEME["text_secondary"]), (col_x, row_y))
                bw = int(52 * min(1.0, cval / max_c))
                pygame.draw.rect(self.screen, ccol, pygame.Rect(col_x + 76, row_y + 3, max(2, bw), 6), border_radius=2)
        y += 162

        # Sensor & Localization Card
        sen_box = pygame.Rect(x, y, pw, 108)
        pygame.draw.rect(self.screen, THEME["bg_card"], sen_box, border_radius=6)
        pygame.draw.rect(self.screen, THEME["border"], sen_box, 1, border_radius=6)
        self.screen.blit(self.font_h2.render("SENSORS & LOCALIZATION", True, THEME["electric_blue"]), (x + 8, y + 6))

        sr = engine.last_sensor_reading
        pe = engine.last_pose_estimate
        s_status = "NOMINAL" if self.ctrl.sensors.healthy else f"FAULT ({self.ctrl.sensors.fault_mode})"
        s_col = THEME["safe_green"] if self.ctrl.sensors.healthy else THEME["danger_red"]
        self.screen.blit(self.font_small.render(f"LiDAR Status: {s_status}", True, s_col), (x + 8, y + 28))
        if sr:
            self.screen.blit(self.font_small.render(f"Min Clear: {sr.min_clearance:.1f}  Front: {sr.front_clearance:.1f}", True, THEME["text_primary"]), (x + 8, y + 46))
            self.screen.blit(self.font_small.render(f"Dynamic Seen: {len(sr.observed_dynamic)}  Tracked: {len(engine.predictor.predictions)}", True, THEME["text_primary"]), (x + 8, y + 64))
        if pe:
            l_col = THEME["safe_green"] if pe.confident else THEME["warning_amber"]
            self.screen.blit(self.font_small.render(f"Loc Est: {pe.estimated_pos} (r={pe.uncertainty_radius:.2f})", True, l_col), (x + 8, y + 82))
        y += 118

        # Failure & Recovery Card
        rec_box = pygame.Rect(x, y, pw, max(82, rect.bottom - y - 10))
        pygame.draw.rect(self.screen, THEME["bg_card"], rec_box, border_radius=6)
        pygame.draw.rect(self.screen, THEME["border"], rec_box, 1, border_radius=6)
        self.screen.blit(self.font_h2.render("FAULT & RECOVERY MONITOR", True, THEME["warning_amber"]), (x + 8, y + 6))
        rm = engine.recovery_manager
        rec_rate = rm.success_rate_percent()
        rec_str = f"{rec_rate:.1f}%" if rec_rate is not None else "N/A"
        self.screen.blit(self.font_small.render(f"Attempts: {rm.attempts} | Success: {rm.successes} | Rate: {rec_str}", True, THEME["text_primary"]), (x + 8, y + 28))
        last_f = engine.failure_detector.fault_history[-1] if engine.failure_detector.fault_history else None
        if last_f:
            self._draw_wrapped_text(f"Last Fault [T{last_f.tick}]: {last_f.details}", x + 8, y + 48, pw - 16, self.font_small, THEME["danger_red"], max_lines=3)
        else:
            self.screen.blit(self.font_small.render("No subsystem faults recorded.", True, THEME["safe_green"]), (x + 8, y + 48))

    def _draw_bottom_dock(self) -> None:
        bx = 278
        bw = self.width - 278 - 324
        by = self.height - 176
        bh = 168

        # Left 56%: Event Timeline
        log_w = int(bw * 0.56)
        log_rect = pygame.Rect(bx, by, log_w, bh)
        self._draw_panel_box(log_rect, "SIMULATION EVENT TIMELINE")

        ly = log_rect.y + 34
        entries = list(self.ctrl.logs)[-7:]
        for entry in entries:
            col = {
                "FAULT": THEME["danger_red"],
                "ERROR": THEME["danger_red"],
                "WARN": THEME["warning_amber"],
                "PREDICT": THEME["warning_amber"],
                "SUCCESS": THEME["safe_green"],
            }.get(entry.level, THEME["text_secondary"])
            msg = f"[T{entry.tick:03d}] {entry.level:<7} {entry.message}"
            if len(msg) > 74:
                msg = msg[:71] + "..."
            self.screen.blit(self.font_small.render(msg, True, col), (log_rect.x + 10, ly))
            ly += 18

        # Right 44%: Live Performance Metrics
        met_rect = pygame.Rect(bx + log_w + 8, by, bw - log_w - 8, bh)
        self._draw_panel_box(met_rect, "LIVE MEASURED PERFORMANCE")
        m = self.ctrl.get_metrics()
        pred_s = f"{m.prediction_accuracy:.1f}%" if m.prediction_accuracy is not None else "N/A"
        gcr_s = f"{m.goal_completion_rate:.1f}%" if m.goal_completion_rate is not None else "N/A"
        rec_s = f"{m.recovery_success_rate:.1f}%" if m.recovery_success_rate is not None else "N/A"

        rows_txt = [
            f"Path Len: {m.path_length:<4}  Time: {m.travel_time_steps:<4}  Nodes: {m.nodes_explored}",
            f"Replans:  {m.replans:<4}  Col:  {m.collisions:<4}  Near-Col: {m.near_collisions}",
            f"Energy:   {m.energy_consumed:<5.1f} Pred Acc: {pred_s:<6} Rec Rate: {rec_s}",
            f"Goal Rate: {gcr_s:<6} Learning Trials: {len(self.ctrl.experience.trial_history)}",
        ]
        my = met_rect.y + 36
        for rtxt in rows_txt:
            self.screen.blit(self.font_small.render(rtxt, True, THEME["text_primary"]), (met_rect.x + 12, my))
            my += 20

        # Trial progression sparkline if multiple trials recorded
        trials = self.ctrl.experience.trial_history[-8:]
        if len(trials) >= 2:
            self.screen.blit(self.font_small.render("Trial Risk Trend:", True, THEME["cyan"]), (met_rect.x + 12, my + 4))
            sx = met_rect.x + 130
            sy = my + 22
            max_r = max(1, max(t.collisions + t.near_collisions for t in trials))
            pts = []
            for idx, tr in enumerate(trials):
                px = sx + idx * 24
                py = sy - int(16 * ((tr.collisions + tr.near_collisions) / max_r))
                pts.append((px, py))
                pygame.draw.circle(self.screen, THEME["cyan"], (px, py), 3)
            pygame.draw.lines(self.screen, THEME["electric_blue"], False, pts, 2)

    def _draw_benchmarks_view(self) -> None:
        for btn in self.bench_buttons:
            btn.draw(self.screen, self.font_body)

        status_txt = (
            "Executing multi-seed benchmarks across BFS, Dijkstra, A*, and NeuroPath Adaptive..."
            if self.ctrl.benchmark_running
            else (
                f"Showing verified benchmark across seeds {self.ctrl.benchmark_report.seeds}"
                if self.ctrl.benchmark_report
                else "Click 'Run Multi-Seed Benchmark' to execute live reproducible trials (no fabricated data)."
            )
        )
        self.screen.blit(self.font_body.render(status_txt, True, THEME["cyan"]), (530, 78))

        # Chart area
        chart_rect = pygame.Rect(24, 110, self.width - 48, self.height - 320)
        self._draw_panel_box(chart_rect, "EMPIRICAL ALGORITHM & LEARNING CHARTS")
        if self.ctrl.benchmark_chart_png:
            if self._cached_chart_bytes != self.ctrl.benchmark_chart_png:
                self._cached_chart_bytes = self.ctrl.benchmark_chart_png
                img = pygame.image.load(io.BytesIO(self.ctrl.benchmark_chart_png))
                self._cached_chart_surf = img
            if self._cached_chart_surf:
                scaled = pygame.transform.smoothscale(
                    self._cached_chart_surf,
                    (chart_rect.width - 20, chart_rect.height - 42),
                )
                self.screen.blit(scaled, (chart_rect.x + 10, chart_rect.y + 34))
        else:
            msg = self.font_h2.render("No benchmark executed yet. Press 'Run Multi-Seed Benchmark' above.", True, THEME["text_secondary"])
            self.screen.blit(msg, (chart_rect.centerx - msg.get_width() // 2, chart_rect.centery))

        # Table area
        tbl_rect = pygame.Rect(24, self.height - 200, self.width - 48, 186)
        self._draw_panel_box(tbl_rect, "MEASURED BENCHMARK SUMMARY TABLE")
        if self.ctrl.benchmark_report:
            header = f"{'Algorithm':<22} {'Goal%':>7} {'PathLen':>9} {'Time':>7} {'Nodes':>9} {'Replans':>9} {'Col':>6} {'NearCol':>9} {'Energy':>8}"
            self.screen.blit(self.font_mono.render(header, True, THEME["cyan"]), (tbl_rect.x + 16, tbl_rect.y + 36))
            ty = tbl_rect.y + 60
            for agg in self.ctrl.benchmark_report.aggregates:
                row = (
                    f"{agg.algorithm:<22} {agg.goal_completion_rate:>6.1f}% "
                    f"{agg.avg_path_length:>9.2f} {agg.avg_travel_time:>7.1f} "
                    f"{agg.avg_nodes_explored:>9.1f} {agg.avg_replans:>9.2f} "
                    f"{agg.avg_collisions:>6.2f} {agg.avg_near_collisions:>9.2f} {agg.avg_energy:>8.2f}"
                )
                col = THEME["safe_green"] if "Adaptive" in agg.algorithm else THEME["text_primary"]
                self.screen.blit(self.font_mono.render(row, True, col), (tbl_rect.x + 16, ty))
                ty += 22

    def _draw_architecture_view(self) -> None:
        panel = pygame.Rect(24, 66, self.width - 48, self.height - 82)
        self._draw_panel_box(panel, "NEUROPATH AI — SYSTEM ARCHITECTURE, ALGORITHMS & COMPETITION GUIDE")

        # Architecture diagram boxes
        y0 = panel.y + 46
        boxes = [
            ("1. ENVIRONMENT (Mod A)", "Solvable Maze + Hazards\nPartial Observability\nOccupancy Belief Grid", THEME["electric_blue"]),
            ("2. DIGITAL TWIN & SENSORS", "360 LiDAR Raycaster\nPose + Drift Model\nBattery & Kinematics", THEME["cyan"]),
            ("3. PREDICTOR (Mod B)", "Velocity & Loop Forecast\nHorizon t+1..t+6\nConflict Early Warning", THEME["warning_amber"]),
            ("4. MULTI-OBJ PLANNER (Mod C)", "State-Expanded A*\nDist+Risk+Turn+Energy\n+Uncertainty+Experience", THEME["safe_green"]),
            ("5. FAULT & LEARNING (D & E)", "Sensor/Actuator/Loc Faults\nHonest Recovery Manager\nSpatial Danger Memory", THEME["purple"]),
        ]
        bw = (panel.width - 48 - 16 * 4) // 5
        for idx, (btitle, bbody, bcol) in enumerate(boxes):
            bx = panel.x + 24 + idx * (bw + 16)
            brect = pygame.Rect(bx, y0, bw, 118)
            pygame.draw.rect(self.screen, THEME["bg_card"], brect, border_radius=8)
            pygame.draw.rect(self.screen, bcol, brect, 2, border_radius=8)
            self.screen.blit(self.font_body.render(btitle, True, bcol), (bx + 10, y0 + 10))
            for li, line in enumerate(bbody.split("\n")):
                self.screen.blit(self.font_small.render(line, True, THEME["text_primary"]), (bx + 10, y0 + 38 + li * 20))
            if idx < len(boxes) - 1:
                ax = brect.right + 2
                ay = brect.centery
                pygame.draw.line(self.screen, THEME["cyan"], (ax, ay), (ax + 12, ay), 2)

        # Mathematical formulation & Judge guide
        col_w = (panel.width - 64) // 2
        left_info = pygame.Rect(panel.x + 24, y0 + 138, col_w, panel.bottom - (y0 + 154))
        right_info = pygame.Rect(panel.x + 40 + col_w, y0 + 138, col_w, panel.bottom - (y0 + 154))
        pygame.draw.rect(self.screen, THEME["bg_card"], left_info, border_radius=8)
        pygame.draw.rect(self.screen, THEME["border"], left_info, 1, border_radius=8)
        pygame.draw.rect(self.screen, THEME["bg_card"], right_info, border_radius=8)
        pygame.draw.rect(self.screen, THEME["border"], right_info, 1, border_radius=8)

        l_lines = [
            ("INNOVATION & COST FUNCTION", THEME["cyan"]),
            ("J(s->s') = w_d*dist + w_r*Risk(s',t) + w_t*Turn", THEME["text_primary"]),
            ("         + w_e*Energy + w_u*Uncertainty + w_x*Exp", THEME["text_primary"]),
            ("", THEME["text_primary"]),
            ("Why NeuroPath AI outperforms standard search:", THEME["safe_green"]),
            ("- Time-indexed conflict checks avoid moving obstacles BEFORE impact.", THEME["text_secondary"]),
            ("- Heading-aware state (r, c, dir) minimizes energy-wasting turns.", THEME["text_secondary"]),
            ("- Transparent spatial risk memory reduces collisions across trials.", THEME["text_secondary"]),
            ("- Honest recovery engine reports unrecoverable states truthfully.", THEME["text_secondary"]),
            ("", THEME["text_primary"]),
            ("LIMITATIONS & FUTURE IMPROVEMENTS", THEME["warning_amber"]),
            ("- Discrete 4-connected grid; future: continuous RRT*/MPC.", THEME["text_secondary"]),
            ("- Kinematic obstacle model; future: Kalman + social-force LSTM.", THEME["text_secondary"]),
        ]
        ly = left_info.y + 14
        for text, col in l_lines:
            self.screen.blit(self.font_body.render(text, True, col), (left_info.x + 14, ly))
            ly += 22

        r_lines = [
            ("JUDGE-FACING LIVE DEMONSTRATION GUIDE", THEME["warning_amber"]),
            ("1. Click 'IMPOSSIBLE CHALLENGE' in the top-right bar.", THEME["text_primary"]),
            ("2. Watch Stages 1-2: Partial observability & LiDAR exploration.", THEME["text_secondary"]),
            ("3. Watch Stages 3-4: Interceptor obstacle + amber predicted path.", THEME["text_secondary"]),
            ("4. Watch Stages 5-7: Corridor turns unsafe -> proactive reroute.", THEME["text_secondary"]),
            ("5. Watch Stages 8-9: Simulated LiDAR dropout -> autonomous recovery.", THEME["text_secondary"]),
            ("6. Watch Stages 10-11: Goal completion & live telemetry report.", THEME["text_secondary"]),
            ("", THEME["text_primary"]),
            ("MANUAL INTERACTIVE TESTS", THEME["cyan"]),
            ("- Use 'Add Static/Moving Obs' to inject live hazards mid-run.", THEME["text_secondary"]),
            ("- Trigger 'Sensor Failure' or 'Nav Failure' to observe recovery.", THEME["text_secondary"]),
            ("- Open 'BENCHMARKS' tab to run 5-seed empirical comparisons.", THEME["text_secondary"]),
        ]
        ry = right_info.y + 14
        for text, col in r_lines:
            self.screen.blit(self.font_body.render(text, True, col), (right_info.x + 14, ry))
            ry += 22

    def _draw_intro_modal(self) -> None:
        overlay = pygame.Surface((self.width, self.height), pygame.SRCALPHA)
        overlay.fill((4, 8, 18, 210))
        self.screen.blit(overlay, (0, 0))

        mw, mh = 720, 460
        mx = (self.width - mw) // 2
        my = (self.height - mh) // 2
        modal = pygame.Rect(mx, my, mw, mh)
        pygame.draw.rect(self.screen, THEME["bg_panel"], modal, border_radius=12)
        pygame.draw.rect(self.screen, THEME["cyan"], modal, 2, border_radius=12)

        t1 = self.font_title.render("NEUROPATH AI", True, THEME["cyan"])
        t2 = self.font_h2.render("Self-Learning Autonomous Robotic Navigation & Predictive Obstacle Intelligence", True, THEME["text_primary"])
        self.screen.blit(t1, (mx + (mw - t1.get_width()) // 2, my + 24))
        self.screen.blit(t2, (mx + (mw - t2.get_width()) // 2, my + 56))

        bullets = [
            "MODULE A — Spatial Intelligence: Partial observability, raycast LiDAR, dynamic occupancy grid.",
            "MODULE B — Predictive Obstacle Intelligence: Trajectory forecasting, conflict detection & proactive evasion.",
            "MODULE C — Multi-Objective Planner: State-augmented A* vs Dijkstra vs BFS with live weight tuning.",
            "MODULE D — Autonomous Fault Recovery: Sensor dropout, localization drift, stall & blocked-path recovery.",
            "MODULE E — Experience Memory: Transparent spatial danger & failure-hotspot learning across trials.",
            "INNOVATION DEMO — 'THE IMPOSSIBLE MAZE CHALLENGE': 11-stage autonomous showcase.",
        ]
        by = my + 106
        for b in bullets:
            pygame.draw.circle(self.screen, THEME["cyan"], (mx + 34, by + 8), 4)
            self.screen.blit(self.font_body.render(b, True, THEME["text_secondary"]), (mx + 48, by))
            by += 36

        note = self.font_small.render(
            "All metrics, predictions, and benchmarks are measured live from deterministic simulation runs.",
            True,
            THEME["safe_green"],
        )
        self.screen.blit(note, (mx + (mw - note.get_width()) // 2, by + 16))

        if self.intro_close_btn:
            self.intro_close_btn.rect = pygame.Rect(self.width // 2 - 120, my + mh - 64, 240, 40)
            self.intro_close_btn.draw(self.screen, self.font_h2)

    def _draw_wrapped_text(
        self,
        text: str,
        x: int,
        y: int,
        max_w: int,
        font: pygame.font.Font,
        color: Tuple[int, int, int],
        max_lines: int = 3,
    ) -> None:
        words = text.split()
        lines: List[str] = []
        cur = ""
        for w in words:
            cand = f"{cur} {w}".strip()
            if font.size(cand)[0] <= max_w:
                cur = cand
            else:
                if cur:
                    lines.append(cur)
                cur = w
        if cur:
            lines.append(cur)
        for i, ln in enumerate(lines[:max_lines]):
            self.screen.blit(font.render(ln, True, color), (x, y + i * 16))
