"""Causal median-3 + bounded One Euro force feedback, independently per arm."""
from __future__ import annotations

from collections import deque
import numpy as np
from .config import ForceFilterCfg


class OneEuroFilter:
    def __init__(self, cfg: ForceFilterCfg):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._history: deque[np.ndarray] = deque(maxlen=3)
        self.value: np.ndarray | None = None
        self.derivative: np.ndarray | None = None
        self.cutoff_hz: np.ndarray | None = None

    def update(self, sample: np.ndarray, dt: float) -> np.ndarray:
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("filter dt must be finite and positive")
        raw = np.array(sample, dtype=float, copy=True)
        if not np.all(np.isfinite(raw)):
            raise ValueError("force sample must be finite")
        if self.value is not None and raw.shape != self.value.shape:
            raise ValueError("force sample shape changed; reset the filter first")
        c = self.cfg
        if not c.enabled:
            return raw
        if self.value is None:
            # Repeat the first sample to give a defined causal median startup.
            self._history.extend([raw.copy(), raw.copy(), raw.copy()])
            self.value = raw.copy()
            self.derivative = np.zeros_like(raw)
            self.cutoff_hz = np.full_like(raw, c.min_cutoff_hz)
            return self.value.copy()
        self._history.append(raw)
        x = np.median(np.stack(self._history), axis=0) if c.median3 else raw
        alpha_d = -np.expm1(-2 * np.pi * c.derivative_cutoff_hz * dt)
        dx = (x - self.value) / dt
        self.derivative += alpha_d * (dx - self.derivative)
        self.cutoff_hz = np.clip(c.min_cutoff_hz + c.beta * np.abs(self.derivative),
                                 c.min_cutoff_hz, c.max_cutoff_hz)
        alpha = -np.expm1(-2 * np.pi * self.cutoff_hz * dt)
        self.value += alpha * (x - self.value)
        return self.value.copy()
