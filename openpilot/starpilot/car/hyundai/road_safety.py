"""Warnings only: a closing vehicle while openpilot is not engaged, and low tire pressure.

Neither ever brakes, steers or changes a setting. The car's own collision warning and braking (FCA) and its own
tire light stay exactly as they are; these add a warning on the comma's screen, with a sound.
"""

import math

# Collision warning while disengaged, from the radar's lead.
COLLISION_MIN_SPEED = 5.0  # m/s (about 11 mph)
COLLISION_MIN_CLOSING = 2.5  # m/s closing on the lead
COLLISION_TTC_S = 2.0  # seconds to reach the lead at the current closing speed
COLLISION_MARGIN_M = 2.0  # stop this far short of the lead
COLLISION_NEEDED_DECEL = 3.0  # m/s^2 needed to avoid it...
COLLISION_DRIVER_SHARE = 0.8  # ...while the car is slowing less than this share of it
COLLISION_SUSTAIN_S = 0.2  # radar must agree this long (a ghost return lasts a frame or two)
# Many cars (this Santa Fe among them) give openpilot no radar tracks: the lead is the camera model's. It counts
# only when the model is sure of it, and must agree a little longer.
COLLISION_VISION_PROB = 0.9
COLLISION_VISION_SUSTAIN_S = 0.4
COLLISION_CLEAR_S = 0.5


def collision_risk(v_ego: float, a_ego: float, distance: float, rel_speed: float) -> bool:
  """Whether the driver must brake hard now and is not braking enough."""
  values = (v_ego, a_ego, distance, rel_speed)
  if not all(math.isfinite(value) for value in values) or v_ego < COLLISION_MIN_SPEED or distance <= 0:
    return False
  closing = -rel_speed
  if closing < COLLISION_MIN_CLOSING or distance / closing > COLLISION_TTC_S:
    return False
  needed = closing ** 2 / (2.0 * max(distance - COLLISION_MARGIN_M, 0.5))
  return needed >= COLLISION_NEEDED_DECEL and -a_ego < COLLISION_DRIVER_SHARE * needed


class CollisionWatch:
  def __init__(self):
    self.risk_s = 0.0
    self.clear_s = 0.0
    self.active = False

  def reset(self) -> bool:
    self.risk_s = self.clear_s = 0.0
    self.active = False
    return False

  def update(self, dt: float, *, watching: bool, v_ego: float, a_ego: float, lead_present: bool, lead_radar: bool,
             lead_distance: float, lead_rel_speed: float, lead_prob: float = 0.0) -> bool:
    """True while the warning should show. watching: openpilot is not engaged and the car is in drive."""
    if not watching:
      return self.reset()
    trusted = lead_radar or (math.isfinite(lead_prob) and lead_prob >= COLLISION_VISION_PROB)
    risk = lead_present and trusted and collision_risk(v_ego, a_ego, lead_distance, lead_rel_speed)
    if risk:
      self.risk_s += dt
      self.clear_s = 0.0
      if self.risk_s >= (COLLISION_SUSTAIN_S if lead_radar else COLLISION_VISION_SUSTAIN_S):
        self.active = True
    else:
      self.risk_s = 0.0
      self.clear_s += dt
      if self.clear_s >= COLLISION_CLEAR_S:
        self.active = False
    return self.active


# Low tire pressure, from the car's TPMS readings (psi; None = no reading yet).
TIRE_LOW_PSI = 28  # US placards for this class of car are mostly 33-36 psi
TIRE_BELOW_OTHERS_PSI = 5  # or this far under the other tires
TIRE_WORSE_PSI = 3  # warn again when it drops this much more
TIRE_REPEAT_S = 30 * 60.0
TIRE_NAMES = {"frontLeft": "Front Left", "frontRight": "Front Right", "rearLeft": "Rear Left", "rearRight": "Rear Right"}


def low_tires(wheels: list[dict], car_warning: bool = False) -> list[tuple[str, int | None]]:
  """[(wheel, psi)] for each tire that is low; the car's own flags count even without a reading."""
  readings = [row.get('pressure') for row in wheels]
  low = []
  for index, row in enumerate(wheels):
    psi = readings[index]
    others = sorted(value for i, value in enumerate(readings) if i != index and value is not None)
    typical = others[len(others) // 2] if others else None
    if row.get('low') or (psi is not None and (psi <= TIRE_LOW_PSI or (typical is not None and psi <= typical - TIRE_BELOW_OTHERS_PSI))):
      low.append((row.get('wheel'), psi))
  if car_warning and not low:
    low.append((None, None))  # the car's tire light is on, wheel unknown
  return low


def tire_message(low: list[tuple[str, int | None]]) -> str:
  wheel, psi = min(low, key=lambda item: item[1] if item[1] is not None else math.inf)
  name = TIRE_NAMES.get(wheel, "")
  if name and psi is not None:
    text = f"{name} {psi} psi"
  elif name:
    text = f"{name} Low"
  else:
    text = "Car Reports Low Pressure"
  more = len([item for item in low if item[0] is not None]) - 1
  return f"{text}{f' (+{more} more)' if more > 0 else ''} - Check Tires"


class TireAlert:
  """One chime when a tire goes low; again only if it gets worse, another tire goes low, or every 30 minutes."""

  def __init__(self):
    self.shown = None  # (wheels, lowest psi)
    self.since_s = 0.0

  def update(self, dt: float, tires: dict | None) -> str | None:
    self.since_s += dt
    if not isinstance(tires, dict) or not isinstance(tires.get('wheels'), list):
      return None
    low = low_tires(tires['wheels'], bool(tires.get('warning')))
    if not low:
      self.shown = None
      return None
    wheels = frozenset(wheel for wheel, _ in low)
    lowest = min((psi for _, psi in low if psi is not None), default=None)
    if self.shown is not None:
      worse = lowest is not None and self.shown[1] is not None and lowest <= self.shown[1] - TIRE_WORSE_PSI
      if not (wheels - self.shown[0]) and not worse and self.since_s < TIRE_REPEAT_S:
        return None
    self.shown = (wheels, lowest)
    self.since_s = 0.0
    return tire_message(low)
