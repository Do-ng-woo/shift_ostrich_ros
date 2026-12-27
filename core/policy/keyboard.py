"""Key-release handling and bounded transitions back to policy READY."""

import math
import queue

import numpy as np

from .contract import DT
from .policy import nominal_index


def ready_blend(start, ready, elapsed, duration):
  u = np.clip(elapsed / duration, 0.0, 1.0)
  weight = u**3 * (10 - 15 * u + 6 * u**2)
  return start + (ready - start) * weight


def stop_step(policy, control_step, speed, window=0.2):
  """Choose a nearby low-flexion reference phase; this is not a contact sensor."""
  offsets = np.arange(math.floor(window / DT) + 1)
  targets = np.stack(
    [
      policy.target(
        policy.nominal[nominal_index(round((control_step + i) * speed))], np.zeros(10)
      )
      for i in offsets
    ]
  )
  # Prefer both knees near standing flexion and a small commanded lateral lean.
  error = (targets - policy.ready)[:, [1, 3, 6, 8]]
  score = np.sum(error**2, axis=1)
  return control_step + int(np.argmin(score))


class HoldInput:
  """A GUI heartbeat cannot restart a gait without a fresh press at READY."""

  def __init__(self, timeout=0.2):
    self.events = queue.SimpleQueue()
    self.timeout = timeout
    self.held = False
    self.last_seen = -math.inf
    self.rising = False
    self.emergency = False
    self.closing = False
    self.released = False
    self.require_release = False

  def poll(self, now):
    self.rising = False
    self.released = False
    while True:
      try:
        key, stamp = self.events.get_nowait()
      except queue.Empty:
        break
      if key == "stop":
        self.emergency = True
        self.held = False
      elif key == "close":
        self.closing = True
        self.held = False
      elif key in (True, False) and now - stamp <= self.timeout:
        if not key:
          self.require_release = False
        value = (
          bool(key)
          and not self.closing
          and not self.emergency
          and not self.require_release
        )
        self.released = self.released or (self.held and not value)
        self.rising = self.rising or (value and not self.held)
        self.held = value
        self.last_seen = stamp
    if now - self.last_seen > self.timeout:
      if self.held:
        self.require_release = True
        self.released = True
      self.held = False
    self.rising = self.rising and self.held
