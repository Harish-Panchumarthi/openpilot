"""Wet road: a little more following distance while the windshield wipers run.

card publishes starpilotCarState.wipersRunning on cars whose wiper signals were checked in their own
drive logs (opendbc hyundai carstate WIPER_CARS). While the wipers have run within the last HOLD_S, the
planner's follow time grows by EXTRA_FOLLOW_S, eased in and out at RAMP_S_PER_S so the gap opens gently.

This only ever lengthens the gap behind a lead. It never shortens it, never changes the set speed, and
does nothing without openpilot longitudinal control.
"""

MAX_AGE_NS = 500_000_000  # starpilotCarState is published with every carState
EXTRA_FOLLOW_S = 0.3
HOLD_S = 30.0  # intermittent and AUTO wipers pause between wipes; rain counts until they have been idle this long
RAMP_S_PER_S = 0.1  # the extra gap eases in (and out) over about 3 s
MAX_FOLLOW_S = 3.0  # the MPC's accepted follow-time range ends here
MAX_STEP_S = 0.1


def capable(cp) -> bool:
  try:
    from opendbc.car.hyundai.carstate import WIPER_CARS
    return bool(cp.brand == 'hyundai' and cp.openpilotLongitudinalControl and not cp.notCar and
                cp.carFingerprint in WIPER_CARS)
  except (AttributeError, ImportError, TypeError):
    return False


def wipers_running(sm, now_ns: int) -> bool:
  try:
    if not (sm.alive['starpilotCarState'] and sm.valid['starpilotCarState']):
      return False
    stamp = int(sm.logMonoTime['starpilotCarState'])
    if not 0 < stamp <= now_ns or now_ns - stamp > MAX_AGE_NS:
      return False
    return bool(sm['starpilotCarState'].wipersRunning)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


class WetRoadFollow:
  def __init__(self):
    self.extra_s = 0.0
    self.last_wet_ns: int | None = None
    self.last_ns = 0

  def update(self, cp, sm, now_ns: int, base_follow_s: float) -> float | None:
    """Follow time to use, or None to keep the planner's own."""
    if not capable(cp):
      return None
    dt = min(max((now_ns - self.last_ns) / 1e9, 0.0), MAX_STEP_S) if self.last_ns else 0.0
    self.last_ns = now_ns
    if wipers_running(sm, now_ns):
      self.last_wet_ns = now_ns
    wet = self.last_wet_ns is not None and 0 <= now_ns - self.last_wet_ns <= HOLD_S * 1e9
    target = EXTRA_FOLLOW_S if wet else 0.0
    step = RAMP_S_PER_S * dt
    self.extra_s = min(target, self.extra_s + step) if self.extra_s < target else max(target, self.extra_s - step)
    if self.extra_s <= 0.0:
      return None
    return min(MAX_FOLLOW_S, max(base_follow_s, base_follow_s + self.extra_s))
