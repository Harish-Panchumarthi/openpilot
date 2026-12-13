"""Earlier braking for a closing vision lead on HKG openpilot longitudinal without radar.

With openpilot longitudinal on these Hyundai/Kia/Genesis cars the radar is switched off, so every
lead comes from the driving model. Its first sightings of a slow or stopped vehicle are often
low-confidence, and the planner waits for a filtered probability above 0.5 and then ramps in braking
gently. On a stopped truck this left the car asking for 0.3 m/s^2 when stopping short already
needed 0.8, and 0.65 when it needed 1.6.

This only ever lowers the planner's acceleration target. It computes the constant deceleration
needed to stop a fixed gap behind the model lead (allowing for the lead's own braking) and holds the
target at or below it:

- uncertain leads (probability 0.25-0.5) get a softened floor capped at 1.2 m/s^2;
- confident leads get the full floor, capped at 3.0 m/s^2 (the planner's own minimum is lower);
- the floor deepens and releases at bounded jerk, and resets on the accelerator.

Nothing here changes steering, engagement, driver monitoring, panda limits or the planner's own
lead handling.
"""
from dataclasses import dataclass
import math

from opendbc.car.hyundai.values import CAR

SOURCES = ('modelV2', 'carState', 'carControl', 'selfdriveState')
MAX_SOURCE_AGE_NS = 250_000_000

STOP_GAP_M = 6.0
MIN_PROB = 0.25
CONFIDENT_PROB = 0.5
CONFIRM_FRAMES = 3          # consecutive model frames at or above MIN_PROB
MIN_EGO_SPEED = 3.0         # below this the low-speed vision stop buffer owns the approach
MIN_NEED = 0.5              # m/s^2; smaller corrections are left to the planner
UNCERTAIN_GAIN = 0.6
UNCERTAIN_MAX = 1.2
CONFIDENT_MAX = 3.0
LEAD_BRAKING = -0.5         # lead acceleration below this is treated as stopping
MAX_RANGE_M = 120.0
DEEPEN_JERK = 3.0           # m/s^3
RELEASE_JERK = 2.0


def owner_for(cp):
  try:
    if (cp.brand == 'hyundai' and cp.carFingerprint in CAR.__members__ and cp.openpilotLongitudinalControl and
        cp.radarUnavailable and not cp.passive and not cp.dashcamOnly and not cp.notCar):
      return VisionBrakeFloor()
  except (AttributeError, TypeError):
    pass
  return None


def required_decel(ego_speed: float, distance: float, lead_speed: float, lead_accel: float) -> float:
  """Constant deceleration (positive m/s^2) that stops STOP_GAP_M behind the lead."""
  closing = ego_speed - lead_speed
  need = closing * closing / (2.0 * max(distance - STOP_GAP_M, 1.0)) if closing > 0.0 else 0.0
  if lead_accel < LEAD_BRAKING and lead_speed >= 0.0:
    room = distance + lead_speed * lead_speed / (2.0 * -lead_accel) - STOP_GAP_M
    need = max(need, ego_speed * ego_speed / (2.0 * max(room, 1.0)))
  return need


def floor_for(prob: float, need: float) -> float | None:
  """Acceleration floor (negative) for one model frame, or None."""
  if need < MIN_NEED:
    return None
  if prob >= CONFIDENT_PROB:
    return -min(need, CONFIDENT_MAX)
  return -min(need * UNCERTAIN_GAIN, UNCERTAIN_MAX)


@dataclass
class FloorState:
  streak: int = 0
  target: float | None = None   # from the latest model frame
  applied: float | None = None  # rate limited


def step(state: FloorState, *, new_frame: bool, prob: float, distance: float, lead_speed: float, lead_accel: float,
         ego_speed: float, dt: float) -> float | None:
  if new_frame:
    plausible = (0.0 < distance <= MAX_RANGE_M and lead_speed >= -1.0 and ego_speed >= MIN_EGO_SPEED)
    state.streak = state.streak + 1 if plausible and prob >= MIN_PROB else 0
    state.target = (floor_for(prob, required_decel(ego_speed, distance, max(lead_speed, 0.0), lead_accel))
                    if state.streak >= CONFIRM_FRAMES else None)
  goal = state.target if state.target is not None else 0.0
  current = state.applied if state.applied is not None else 0.0
  if goal < current:
    current = max(goal, current - DEEPEN_JERK * dt)
  else:
    current = min(goal, current + RELEASE_JERK * dt)
  state.applied = current if current < 0.0 else None
  return state.applied


class VisionBrakeFloor:
  def __init__(self):
    self.reset()

  def reset(self):
    self.state = FloorState()
    self.drive_id = 0
    self.last_model_ns = 0
    self.last_now_ns = 0

  def sample(self, sm, *, now_ns, drive_id, target, accel_min, active):
    try:
      if type(drive_id) is not int or drive_id <= 0 or type(now_ns) is not int or now_ns <= drive_id:
        self.reset()
        return target
      if drive_id != self.drive_id:
        self.reset()
        self.drive_id = drive_id
      car = sm['carState']
      fresh = all(sm.valid[name] and sm.alive[name] and drive_id < sm.logMonoTime[name] <= now_ns and
                  now_ns - sm.logMonoTime[name] <= MAX_SOURCE_AGE_NS for name in SOURCES)
      if (not active or not fresh or not car.canValid or car.canTimeout or car.gasPressed or car.brakePressed or
          not sm['carControl'].longActive or not sm['selfdriveState'].enabled):
        self.reset()
        self.drive_id = drive_id
        return target
      leads = sm['modelV2'].leadsV3
      if len(leads) == 0:
        self.reset()
        self.drive_id = drive_id
        return target
      lead = leads[0]
      values = (float(lead.prob), float(lead.x[0]), float(lead.v[0]), float(lead.a[0]), float(car.vEgo), float(target), float(accel_min))
      if not all(math.isfinite(value) for value in values) or not 0.0 <= values[0] <= 1.0:
        self.reset()
        self.drive_id = drive_id
        return target
      model_ns = sm.logMonoTime['modelV2']
      dt = min(max((now_ns - self.last_now_ns) / 1e9, 0.0), 0.1) if self.last_now_ns else 0.05
      self.last_now_ns = now_ns
      floor = step(self.state, new_frame=model_ns > self.last_model_ns, prob=values[0], distance=values[1],
                   lead_speed=values[2], lead_accel=values[3], ego_speed=values[4], dt=dt)
      self.last_model_ns = max(self.last_model_ns, model_ns)
      if floor is None:
        return target
      return min(target, max(floor, accel_min))
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError):
      self.reset()
      return target
