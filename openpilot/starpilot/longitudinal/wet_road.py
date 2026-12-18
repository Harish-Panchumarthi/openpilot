"""Wet road: a little more following distance while the windshield wipers run.

card publishes starpilotCarState.wipersRunning on cars whose wiper signals were checked in their own
drive logs (opendbc hyundai carstate WIPER_CARS). While the wipers have run within the last HOLD_S, the
planner's follow time grows by EXTRA_FOLLOW_S, eased in and out at RAMP_S_PER_S so the gap opens gently.

Slippery road: when the car's traction or stability control (or ABS) acts, or the front and rear wheels turn
at clearly different speeds (wheel spin), the road counts as wet for SLIPPERY_HOLD_S.

Curve speed (starpilot/curve_speed/host.py) also plans corners with WET_CURVE_REDUCTION less lateral
acceleration while wet. This only ever lengthens the gap behind a lead and lowers corner speeds. It never shortens it, never changes the set speed, and
does nothing without openpilot longitudinal control.
"""

MAX_AGE_NS = 500_000_000  # starpilotCarState is published with every carState
EXTRA_FOLLOW_S = 0.3
HOLD_S = 30.0  # intermittent and AUTO wipers pause between wipes; rain counts until they have been idle this long
RAMP_S_PER_S = 0.1  # the extra gap eases in (and out) over about 3 s
MAX_FOLLOW_S = 3.0  # the MPC's accepted follow-time range ends here
MAX_STEP_S = 0.1
# Curve speed: plan corners with this much less lateral acceleration while wet (about 8% lower corner speed).
WET_CURVE_REDUCTION = 0.15
SLIPPERY_HOLD_S = 300.0  # after traction control acts or the wheels spin, stay careful for 5 minutes
SLIP_MIN_SPEED = 5.0  # m/s; wheel speeds disagree in tight, slow turns
SLIP_RATIO = 0.10  # front and rear axle speeds 10% apart
SLIP_SUSTAIN_S = 0.3
CAR_STATE_MAX_AGE_NS = 500_000_000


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


def traction_active(sm, now_ns: int) -> bool:
  """The car's traction or stability control, or ABS, is acting right now."""
  try:
    if not (sm.alive['starpilotCarState'] and sm.valid['starpilotCarState']):
      return False
    stamp = int(sm.logMonoTime['starpilotCarState'])
    if not 0 < stamp <= now_ns or now_ns - stamp > MAX_AGE_NS:
      return False
    state = sm['starpilotCarState']
    return bool(state.carExtrasAvailable and state.tractionActive)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def axle_slip(wheel_speeds, v_ego: float) -> float:
  """How far apart the front and rear axle speeds are, as a fraction of the car's speed."""
  front = (float(wheel_speeds.fl) + float(wheel_speeds.fr)) / 2
  rear = (float(wheel_speeds.rl) + float(wheel_speeds.rr)) / 2
  return abs(front - rear) / max(float(v_ego), 1.0)


class WheelSlip:
  """Front and rear axles turning at clearly different speeds for SLIP_SUSTAIN_S (wheel spin)."""

  def __init__(self):
    self.since_ns: int | None = None

  def update(self, sm, now_ns: int, car_state=None) -> bool:
    """car_state: the caller's current CarState, when it does not subscribe to carState itself."""
    try:
      if car_state is None:
        if 'carState' not in sm.data or not sm.valid['carState']:
          self.since_ns = None
          return False
        stamp = int(sm.logMonoTime['carState'])
        car_state = sm['carState']
      else:
        stamp = now_ns
      v_ego = float(car_state.vEgo)
      if not 0 < stamp <= now_ns or now_ns - stamp > CAR_STATE_MAX_AGE_NS or v_ego < SLIP_MIN_SPEED:
        self.since_ns = None
        return False
      slipping = axle_slip(car_state.wheelSpeeds, v_ego) >= SLIP_RATIO
    except (AttributeError, KeyError, TypeError, ValueError, ZeroDivisionError):
      self.since_ns = None
      return False
    if not slipping:
      self.since_ns = None
      return False
    self.since_ns = now_ns if self.since_ns is None else self.since_ns
    return now_ns - self.since_ns >= SLIP_SUSTAIN_S * 1e9


class WetHold:
  """Wet while the wipers ran within the last HOLD_S, or slippery within SLIPPERY_HOLD_S, on capable cars only."""

  def __init__(self):
    self.last_wet_ns: int | None = None
    self.last_slippery_ns: int | None = None
    self.slip = WheelSlip()

  @property
  def slippery(self) -> bool:
    return self.last_slippery_ns is not None

  def update(self, cp, sm, now_ns: int, car_state=None) -> bool:
    if not capable(cp):
      self.last_wet_ns = self.last_slippery_ns = None
      return False
    if wipers_running(sm, now_ns):
      self.last_wet_ns = now_ns
    if self.slip.update(sm, now_ns, car_state) or traction_active(sm, now_ns):
      self.last_slippery_ns = now_ns
    if self.last_slippery_ns is not None and not 0 <= now_ns - self.last_slippery_ns <= SLIPPERY_HOLD_S * 1e9:
      self.last_slippery_ns = None
    wet = self.last_wet_ns is not None and 0 <= now_ns - self.last_wet_ns <= HOLD_S * 1e9
    return wet or self.slippery


class WetRoadFollow:
  def __init__(self):
    self.extra_s = 0.0
    self.hold = WetHold()
    self.last_ns = 0

  def update(self, cp, sm, now_ns: int, base_follow_s: float) -> float | None:
    """Follow time to use, or None to keep the planner's own."""
    if not capable(cp):
      return None
    dt = min(max((now_ns - self.last_ns) / 1e9, 0.0), MAX_STEP_S) if self.last_ns else 0.0
    self.last_ns = now_ns
    wet = self.hold.update(cp, sm, now_ns)
    target = EXTRA_FOLLOW_S if wet else 0.0
    step = RAMP_S_PER_S * dt
    self.extra_s = min(target, self.extra_s + step) if self.extra_s < target else max(target, self.extra_s - step)
    if self.extra_s <= 0.0:
      return None
    return min(MAX_FOLLOW_S, max(base_follow_s, base_follow_s + self.extra_s))
