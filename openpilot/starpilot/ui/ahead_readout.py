"""What the car is responding to ahead, for the compact screen's top-right card.

Takes the place of the speed-limit sign when that sign is hidden (a head-up display already shows the
limit). Shows the vehicle the driving model is tracking in the path, or else the stop the planner is
approaching, as the time to reach it at the current speed (for a vehicle, the following gap in seconds),
coloured by how hard stopping behind it would need to brake.

Display only: nothing here feeds control.
"""
from dataclasses import dataclass, replace
import math

from openpilot.starpilot.longitudinal.hkg_vision_brake_floor import required_decel

MIN_PROB = 0.25          # the brake floor starts acting at this confidence, so show it from here
CONFIDENT_PROB = 0.5
MAX_RANGE_M = 120.0
CAUTION_DECEL = 0.5      # m/s^2 needed to stop behind it
BRAKE_DECEL = 2.0
STOP_KINDS = {1: 'light', 2: 'sign', 3: 'stop'}
FEET_PER_METER = 3.28084
MIN_TIME_SPEED = 2.0     # m/s: below this a time to reach it means little; the card says Close or Ahead
CLOSE_M = 8.0
MAX_SECONDS = 9.9


@dataclass(frozen=True)
class AheadReadout:
  kind: str            # 'vehicle', 'light', 'sign' or 'stop'
  distance_m: float
  level: str           # 'info', 'caution' or 'brake'
  uncertain: bool = False
  seconds: float | None = None  # time to reach it at the current speed; None when nearly stopped


def _finite(value) -> float | None:
  try:
    number = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return number if math.isfinite(number) else None


def vehicle_readout(model, ego_speed) -> AheadReadout | None:
  try:
    lead = model.leadsV3[0]
    prob, distance = _finite(lead.prob), _finite(lead.x[0])
    lead_speed, lead_accel = _finite(lead.v[0]), _finite(lead.a[0])
  except (AttributeError, IndexError, TypeError):
    return None
  speed = _finite(ego_speed)
  if None in (prob, distance, lead_speed, lead_accel, speed):
    return None
  if prob < MIN_PROB or not 0.0 < distance <= MAX_RANGE_M:
    return None
  need = required_decel(max(speed, 0.0), distance, max(lead_speed, 0.0), lead_accel)
  level = 'brake' if need >= BRAKE_DECEL else 'caution' if need >= CAUTION_DECEL else 'info'
  return AheadReadout('vehicle', distance, level, uncertain=prob < CONFIDENT_PROB)


def stop_readout(plan) -> AheadReadout | None:
  try:
    kind = STOP_KINDS.get(int(plan.stopKind))
    distance = _finite(plan.stopDistanceM)
  except (AttributeError, TypeError, ValueError):
    return None
  if kind is None or distance is None or not 0.0 < distance <= 300.0:
    return None
  return AheadReadout(kind, distance, 'info')


def ahead_readout(model, ego_speed, plan) -> AheadReadout | None:
  """The nearer of the tracked vehicle and the planned stop; a vehicle that needs braking wins."""
  vehicle = vehicle_readout(model, ego_speed) if model is not None else None
  stop = stop_readout(plan) if plan is not None else None
  if vehicle is None or stop is None:
    chosen = vehicle or stop
  elif vehicle.level != 'info' or vehicle.distance_m <= stop.distance_m:
    chosen = vehicle
  else:
    chosen = stop
  if chosen is None:
    return None
  speed = _finite(ego_speed)
  seconds = chosen.distance_m / speed if speed is not None and speed >= MIN_TIME_SPEED else None
  return replace(chosen, seconds=seconds)


def time_text(readout: AheadReadout) -> tuple[str, str]:
  """Seconds to reach it (the following gap for a vehicle); a word when nearly stopped."""
  if readout.seconds is None:
    return ("Close" if readout.distance_m <= CLOSE_M else "Ahead"), ""
  if readout.seconds > MAX_SECONDS:
    return "10+", "sec"
  return f"{readout.seconds:.1f}", "sec"


def distance_text(distance_m: float, metric: bool) -> tuple[str, str]:
  if metric:
    return str(int(round(distance_m))), 'm'
  feet = distance_m * FEET_PER_METER
  return (str(int(round(feet / 10.0) * 10)) if feet >= 100 else str(int(round(feet)))), 'ft'
