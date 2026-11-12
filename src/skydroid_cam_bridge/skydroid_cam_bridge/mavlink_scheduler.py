"""This module sends each message at its MAV_CMD_SET_MESSAGE_INTERVAL interval and once on MAV_CMD_REQUEST_MESSAGE."""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable

DISABLED = -1
DEFAULT = 0
# The bridge loop ticks on every received message, so an unfloored short period emits at the inbound message rate.
MIN_INTERVAL_US = 10_000
LOG_THROTTLE_S = 5.0


class IntervalScheduler:
    """Thread-safe interval table; emitters run outside the lock."""

    def __init__(self, logger=None):
        self._log = logger or logging.getLogger('skydroid_cam_bridge.mavlink_scheduler')
        self._lock = threading.Lock()
        self._emitters: dict[int, Callable[[], object]] = {}
        self._defaults: dict[int, int] = {}
        self._intervals: dict[int, int] = {}
        self._due: dict[int, float] = {}
        self._once: list[int] = []
        self._warned: dict[int, float] = {}

    def register(self, msg_id: int, emit: Callable[[], object], default_interval_us: int = DISABLED) -> None:
        """Emitter of msg_id and the interval that SET_MESSAGE_INTERVAL 0 selects."""
        msg_id = int(msg_id)
        with self._lock:
            self._emitters[msg_id] = emit
            self._defaults[msg_id] = int(default_interval_us)
            if default_interval_us > 0 and msg_id not in self._intervals:
                self._intervals[msg_id] = max(int(default_interval_us), MIN_INTERVAL_US)

    def supports(self, msg_id: int) -> bool:
        with self._lock:
            return int(msg_id) in self._emitters

    def set_interval(self, msg_id: int, interval_us: float) -> bool:
        """Apply a SET_MESSAGE_INTERVAL value: -1 stops, 0 selects the default; False below -1 or not a number."""
        try:
            value = int(interval_us)
        except (TypeError, ValueError, OverflowError):
            return False
        if value < DISABLED:
            return False
        msg_id = int(msg_id)
        with self._lock:
            if value == DEFAULT:
                value = self._defaults.get(msg_id, DISABLED)
            self._due.pop(msg_id, None)
            if value <= 0:
                self._intervals.pop(msg_id, None)
            else:
                self._intervals[msg_id] = max(value, MIN_INTERVAL_US)
        return True

    def interval_us(self, msg_id: int) -> int:
        with self._lock:
            return self._intervals.get(int(msg_id), DISABLED)

    def request_once(self, msg_id: int) -> None:
        msg_id = int(msg_id)
        with self._lock:
            if msg_id not in self._once:
                self._once.append(msg_id)

    def tick(self, now_mono: float | None = None) -> list[int]:
        now = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            due = list(self._once)
            self._once.clear()
            for msg_id, interval in self._intervals.items():
                period = interval / 1e6
                nxt = self._due.get(msg_id)
                if nxt is None or now >= nxt:
                    if msg_id not in due:
                        due.append(msg_id)
                    # A tick a period or more late re-anchors to now, so no burst of emits follows.
                    self._due[msg_id] = now + period if nxt is None or now - nxt >= period else nxt + period
            emitters = [(i, self._emitters[i]) for i in due if i in self._emitters]
        for msg_id, emit in emitters:
            try:
                emit()
            except Exception as e:
                if now - self._warned.get(msg_id, -LOG_THROTTLE_S) >= LOG_THROTTLE_S:
                    self._warned[msg_id] = now
                    self._log.warning(f'mavlink message {msg_id}  {e}')
        return due
