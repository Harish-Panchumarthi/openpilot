"""Unresponsive driver: move to the far-right lane, then stop.

openpilot's own response to a driver who ignores the terminal "DISENGAGE IMMEDIATELY" alarm for
five seconds (driverMonitoringState.noResponseForceDecel) is to slow to a stop in the current lane.
Stopping in a fast interstate lane invites a rear-end crash, so this first moves the car to the
far-right lane at normal speed and only then lets that gradual stop begin.

Every lane change goes through the normal lane-change path (selfdrive/controls/lib/desire_helper.py):
it starts only while the car's blind-spot monitor is clear, after the usual confirmation delay, into
a lane the model sees with both lines painted. Here that rule is stricter than for a driver-signalled
change. A right lane that is splitting away from the road (an exit) does not count.

Bounds: it never runs without blind-spot monitoring, below the lane-change speed, or for longer
than MOVE_MAX_S. Then the stop begins wherever the car is. The alarm keeps sounding the whole time.
Any driver response clears the no-response state and ends this at once. The car's turn signal and
hazard lights cannot be operated (that would need safety-code changes), so the lane changes are
unsignalled.
"""

from dataclasses import dataclass, replace
from enum import IntEnum
import math

from openpilot.starpilot.lateral.adjacent_lane_evidence import (
  WINDOW_SAMPLES, WINDOW_START_M, _at, _points, _speed, _window_m, adjacent_lane_available,
)


class Phase(IntEnum):
  IDLE = 0
  MOVING_RIGHT = 1  # keep speed, change lanes to the right when clear
  STOPPING = 2      # at the far right (or out of time): openpilot's gradual stop in lane


MOVE_MAX_S = 30.0          # longest the car keeps speed with an unresponsive driver
SETTLE_S = 2.0             # no usable lane to the right for this long: already at the far right
MIN_OUTER_LINE_PROB = 0.5  # the target lane's outer line must be painted and seen
MIN_LANE_WIDTH_M = 3.0     # interstate lanes are 3.6 m; narrower is a shoulder or a merge taper
EXIT_DIVERGE_M = 1.0       # target lane this much wider at the far end than near: an exit splitting off


def right_lane_diverging(model) -> bool:
  """The lane to the right is splitting away from the road (an exit lane or ramp)."""
  try:
    inner = _points(model.laneLines[2])
    outer = _points(model.laneLines[3])
    if inner is None or outer is None:
      return True
    window = min(_window_m(_speed(model)), inner[0][-1])
    if window <= WINDOW_START_M:
      return True
    step = (window - WINDOW_START_M) / (WINDOW_SAMPLES - 1)
    xs = [WINDOW_START_M + i * step for i in range(WINDOW_SAMPLES)]
    widths = [abs(_at(outer, x) - _at(inner, x)) for x in xs]
    if not all(math.isfinite(w) for w in widths):
      return True
    near = sum(widths[:4]) / 4
    far = sum(widths[-4:]) / 4
    return far - near > EXIT_DIVERGE_M
  except (AttributeError, IndexError, TypeError, ValueError):
    return True


def right_lane_usable(model) -> bool:
  """A full, painted lane to the right that continues with the road."""
  try:
    if len(model.laneLineProbs) != 4 or model.laneLineProbs[3] < MIN_OUTER_LINE_PROB:
      return False
  except (AttributeError, TypeError):
    return False
  return adjacent_lane_available(model, 1, MIN_LANE_WIDTH_M) and not right_lane_diverging(model)


@dataclass
class EmergencyPullover:
  dt: float
  phase: Phase = Phase.IDLE
  elapsed_s: float = 0.0
  no_lane_s: float = 0.0

  def reset(self) -> None:
    self.phase = Phase.IDLE
    self.elapsed_s = 0.0
    self.no_lane_s = 0.0

  def update(self, *, no_response: bool, lateral_active: bool, blind_spot_available: bool, speed_mps: float,
             lane_change_min_speed_mps: float, right_lane: bool, lane_change_active: bool) -> Phase:
    if not no_response or not lateral_active:
      self.reset()
      return self.phase
    if self.phase == Phase.IDLE:
      self.phase = Phase.MOVING_RIGHT
    else:
      self.elapsed_s += self.dt
    if self.phase == Phase.STOPPING:
      return self.phase

    self.no_lane_s = 0.0 if right_lane else self.no_lane_s + self.dt
    out_of_time = self.elapsed_s >= MOVE_MAX_S
    cannot_change = not blind_spot_available or not math.isfinite(speed_mps) or speed_mps < lane_change_min_speed_mps
    at_far_right = self.no_lane_s >= SETTLE_S
    # A lane change already under way finishes before the stop starts.
    if (out_of_time or cannot_change or at_far_right) and not lane_change_active:
      self.phase = Phase.STOPPING
    return self.phase


def hold_speed(no_response_force_decel: bool, phase: int, model_fresh: bool) -> bool:
  """controlsd: postpone openpilot's no-response stop only while the model process is moving the car right.

  A stale or invalid model message never postpones it.
  """
  return bool(no_response_force_decel and model_fresh and phase == Phase.MOVING_RIGHT)


EMERGENCY_CONFIRM_S = 1.0  # blind spot and lane must stay clear this long before each change


def emergency_policy(policy):
  """The driver's lane-change settings with automatic, chained right changes for the emergency."""
  return replace(policy, enabled=True, auto_lane_change=True, one_per_signal=False,
                 auto_delay_s=max(EMERGENCY_CONFIRM_S, policy.auto_delay_s), auto_requires_cruise=False)


class SignalRight:
  """carState as the lane-change logic should see it during the emergency: right signal only."""
  leftBlinker = False
  rightBlinker = True

  def __init__(self, car_state):
    self._car_state = car_state

  def __getattr__(self, name):
    return getattr(self._car_state, name)
