"""
Reusable UI Controls for the Futuristic Robotics Research Dashboard.
Provides crisp dark-navy buttons, weight sliders, and scrollable telemetry logs.
"""
from __future__ import annotations

from typing import Callable, Optional, Tuple
import pygame

from neuropath_ai.config import THEME


class Button:
    """Interactive dark-navy tactical button with glowing border on hover/active."""

    def __init__(
        self,
        rect: pygame.Rect,
        label: str,
        callback: Callable[[], None],
        accent: Tuple[int, int, int] = THEME["cyan"],
        active: bool = False,
        font_size: int = 13,
    ) -> None:
        self.rect = rect
        self.label = label
        self.callback = callback
        self.accent = accent
        self.active = active
        self.font_size = font_size
        self.hovered = False
        self.enabled = True

    def handle_event(self, event: pygame.event.Event) -> bool:
        if not self.enabled:
            return False
        if event.type == pygame.MOUSEMOTION:
            self.hovered = self.rect.collidepoint(event.pos)
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.rect.collidepoint(event.pos):
                self.callback()
                return True
        return False

    def draw(self, surface: pygame.Surface, font: pygame.font.Font) -> None:
        bg = THEME["bg_card_alt"] if (self.hovered or self.active) else THEME["bg_card"]
        if not self.enabled:
            bg = (14, 20, 32)
        border_col = self.accent if (self.hovered or self.active) else THEME["border"]

        pygame.draw.rect(surface, bg, self.rect, border_radius=6)
        pygame.draw.rect(surface, border_col, self.rect, width=2 if self.active else 1, border_radius=6)

        if self.active:
            dot_rect = pygame.Rect(self.rect.x + 8, self.rect.centery - 3, 6, 6)
            pygame.draw.rect(surface, self.accent, dot_rect, border_radius=3)

        text_col = THEME["text_primary"] if self.enabled else THEME["text_muted"]
        txt = font.render(self.label, True, text_col)
        tx = self.rect.centerx - txt.get_width() // 2 + (5 if self.active else 0)
        ty = self.rect.centery - txt.get_height() // 2
        surface.blit(txt, (tx, ty))


class Slider:
    """Horizontal numeric slider for live cost-function weight tuning."""

    def __init__(
        self,
        rect: pygame.Rect,
        label: str,
        min_val: float,
        max_val: float,
        initial_val: float,
        on_change: Callable[[float], None],
        step: float = 0.1,
        accent: Tuple[int, int, int] = THEME["cyan"],
    ) -> None:
        self.rect = rect
        self.label = label
        self.min_val = min_val
        self.max_val = max_val
        self.value = initial_val
        self.on_change = on_change
        self.step = step
        self.accent = accent
        self.dragging = False

    def _set_from_x(self, mouse_x: int) -> None:
        ratio = max(0.0, min(1.0, (mouse_x - self.rect.x) / max(1, self.rect.width)))
        raw = self.min_val + ratio * (self.max_val - self.min_val)
        snapped = round(round(raw / self.step) * self.step, 2)
        self.value = max(self.min_val, min(self.max_val, snapped))
        self.on_change(self.value)

    def handle_event(self, event: pygame.event.Event) -> bool:
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            hit = self.rect.inflate(8, 14)
            if hit.collidepoint(event.pos):
                self.dragging = True
                self._set_from_x(event.pos[0])
                return True
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if self.dragging:
                self.dragging = False
                return True
        elif event.type == pygame.MOUSEMOTION and self.dragging:
            self._set_from_x(event.pos[0])
            return True
        return False

    def draw(self, surface: pygame.Surface, font: pygame.font.Font) -> None:
        # Label + value above track
        lbl = font.render(f"{self.label}", True, THEME["text_secondary"])
        val_txt = font.render(f"{self.value:.2f}", True, self.accent)
        surface.blit(lbl, (self.rect.x, self.rect.y - 16))
        surface.blit(val_txt, (self.rect.right - val_txt.get_width(), self.rect.y - 16))

        # Track
        track_y = self.rect.centery
        pygame.draw.line(surface, THEME["border"], (self.rect.x, track_y), (self.rect.right, track_y), 4)
        ratio = (self.value - self.min_val) / max(1e-6, self.max_val - self.min_val)
        knob_x = int(self.rect.x + ratio * self.rect.width)
        pygame.draw.line(surface, self.accent, (self.rect.x, track_y), (knob_x, track_y), 4)
        pygame.draw.circle(surface, THEME["text_primary"], (knob_x, track_y), 6)
        pygame.draw.circle(surface, self.accent, (knob_x, track_y), 6, 2)
