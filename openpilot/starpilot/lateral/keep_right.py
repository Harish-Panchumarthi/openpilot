"""Keep right on roads without lane markings.

On residential streets with no painted lines the driving model tends to hold
the middle of the road. While lateral control is engaged, this adds a small,
bounded curvature bias that moves the car toward the right side of the road,
keeping a fixed clearance from the right road edge.

It only ever biases to the right of the model's own path, fades out as soon as
the model moves away from the right edge on its own (for example to go around a
parked car) or the road is not clearly an unmarked street, and stops immediately on driver
steering, turn signal or lane change. It never adds authority beyond the
normal curvature limits applied downstream.
"""

from dataclasses import dataclass
import math
from typing import Any

import numpy as np

from openpilot.common.scalar_clip import clip_scalar


MIN_SPEED = 3.0           # m/s
MAX_SPEED = 20.0          # m/s, about 45 mph: residential and collector streets
MAX_LANE_PROB = 0.3       # both near lane lines below this means "unmarked"
MAX_RIGHT_EDGE_STD = 0.5  # the right edge is what we keep clearance from: it must be confident
MAX_LEFT_EDGE_STD = 1.0   # the left edge only sanity-checks the road width
MIN_ROAD_WIDTH = 5.0      # narrower roads leave no room to move over
MAX_ROAD_WIDTH = 12.0     # wider usually means a multi-lane road with faded paint
RIGHT_CLEARANCE = 1.6     # car center to right edge (about 0.65 m gap for a 1.9 m wide car)
MAX_SHIFT = 1.0           # never target more than this right of the model path
MAX_GAP_BEND = 0.4        # path not parallel to the right edge: the model is maneuvering
MAX_GAP_JUMP = 0.5        # model suddenly further from the edge: it is going around something
GAP_TAU = 4.0
MAX_PATH_STD = 0.5
MAX_BASE_LAT_ACCEL = 1.0  # m/s^2; turning or curving hard: stay out
GAIN = 0.5
MAX_CORRECTION = 0.0012   # same ceiling as lane centering
ACQUIRE_TAU = 1.5
RELEASE_TAU = 0.3


@dataclass(frozen=True)
class KeepRightInput:
  model: Any
  model_valid: bool
  base_curvature: float
  speed_mps: float
  lateral_active: bool
  elapsed_seconds: float
  turn_signal_active: bool = False
  driver_override: bool = False
  lane_change_active: bool = False


def _at(path: Any, distance: float) -> float | None:
  try:
    x = np.asarray(path.x, dtype=float)
    y = np.asarray(path.y, dtype=float)
  except (AttributeError, TypeError, ValueError):
    return None
  if x.ndim != 1 or len(x) < 2 or len(x) != len(y) or not x[0] <= distance <= x[-1]:
    return None
  value = float(np.interp(distance, x, y))
  return value if math.isfinite(value) else None


def _std_at(model: Any, distance: float) -> float | None:
  try:
    x = np.asarray(model.position.x, dtype=float)
    s = np.asarray(model.position.yStd, dtype=float)
  except (AttributeError, TypeError, ValueError):
    return None
  if x.ndim != 1 or len(x) < 2 or len(x) != len(s) or not x[0] <= distance <= x[-1]:
    return None
  return float(np.interp(distance, x, s))


def lookahead(speed: float) -> float:
  return clip_scalar(speed * 1.5, 10.0, 30.0)


def right_gap(model: Any, speed: float) -> float | None:
  """Distance (m) from the model path to the right road edge on an unmarked road, or None."""
  try:
    probs = model.laneLineProbs
    edge_stds = model.roadEdgeStds
    edges = model.roadEdges
    if len(probs) < 3 or len(edges) < 2 or len(edge_stds) < 2:
      return None
    if not (float(probs[1]) < MAX_LANE_PROB and float(probs[2]) < MAX_LANE_PROB):
      return None
    if not (0.0 <= float(edge_stds[1]) <= MAX_RIGHT_EDGE_STD and 0.0 <= float(edge_stds[0]) <= MAX_LEFT_EDGE_STD):
      return None
  except (AttributeError, IndexError, TypeError, ValueError):
    return None

  far = lookahead(speed)
  gaps = []
  for distance in (far * 0.5, far):
    left, right = _at(edges[0], distance), _at(edges[1], distance)
    model_y, path_std = _at(model.position, distance), _std_at(model, distance)
    if left is None or right is None or model_y is None or path_std is None:
      return None
    if not 0.0 <= path_std <= MAX_PATH_STD:
      return None
    if not MIN_ROAD_WIDTH <= right - left <= MAX_ROAD_WIDTH or not left < model_y < right:
      return None
    gaps.append(right - model_y)
  if abs(gaps[1] - gaps[0]) > MAX_GAP_BEND:
    return None
  return gaps[1]


def target_error(model: Any, speed: float) -> float | None:
  """Rightward distance (m) from the model path to the keep-right target, or None."""
  gap = right_gap(model, speed)
  return None if gap is None else clip_scalar(gap - RIGHT_CLEARANCE, 0.0, MAX_SHIFT)


class KeepRightController:
  def __init__(self) -> None:
    self.correction = 0.0
    self.typical_gap: float | None = None
    self.reason = 'inactive'

  def reset(self) -> None:
    self.correction = 0.0
    self.typical_gap = None

  def _fade(self, dt: float) -> None:
    self.correction *= math.exp(-dt / RELEASE_TAU)
    if abs(self.correction) < 1e-9:
      self.correction = 0.0

  def update(self, obs: KeepRightInput) -> float:
    """Return the curvature to command: base plus a bounded keep-right bias."""
    base = obs.base_curvature
    if not isinstance(base, (int, float)) or not math.isfinite(base):
      self.reset()
      self.reason = 'invalid_input'
      return base
    dt = obs.elapsed_seconds if isinstance(obs.elapsed_seconds, (int, float)) and math.isfinite(obs.elapsed_seconds) else 0.0
    speed = obs.speed_mps
    if (not obs.lateral_active or not obs.model_valid or obs.driver_override or obs.lane_change_active or dt <= 0.0
        or not isinstance(speed, (int, float)) or not math.isfinite(speed)):
      self.reset()
      self.reason = 'inactive'
      return base
    if obs.turn_signal_active or not MIN_SPEED <= speed <= MAX_SPEED or abs(base) * speed * speed > MAX_BASE_LAT_ACCEL:
      self._fade(dt)
      self.reason = 'paused'
      return base + self.correction

    gap = right_gap(obs.model, speed)
    if gap is None:
      self._fade(dt)
      self.typical_gap = None
      self.reason = 'not_unmarked'
      return base + self.correction
    if self.typical_gap is not None and gap > self.typical_gap + MAX_GAP_JUMP:
      # The model moved away from the edge on its own (parked car, pedestrian,
      # debris): never pull back toward it. Hold the reference until it returns.
      self._fade(dt)
      self.reason = 'model_avoiding'
      return base + self.correction
    self.typical_gap = gap if self.typical_gap is None else \
      self.typical_gap + (gap - self.typical_gap) * (1.0 - math.exp(-dt / GAP_TAU))

    error = clip_scalar(gap - RIGHT_CLEARANCE, 0.0, MAX_SHIFT)
    # Model y and openpilot curvature are both positive to the right (as in lane_centering).
    desired = clip_scalar(GAIN * 2.0 * error / lookahead(speed) ** 2, 0.0, MAX_CORRECTION)
    self.correction += (desired - self.correction) * (1.0 - math.exp(-dt / ACQUIRE_TAU))
    self.correction = clip_scalar(self.correction, 0.0, MAX_CORRECTION)
    self.reason = 'active'
    return base + self.correction
