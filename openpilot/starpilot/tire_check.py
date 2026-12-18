"""Tire check from wheel speeds, for the StarPilot app only.

A tire that is losing air has a slightly smaller rolling radius, so it turns slightly faster than the
others. While driving straight at a steady highway speed, each wheel's speed is compared with the
average of all four and smoothed over minutes. After CHECK_MIN_S of such driving, a wheel that turns
SUSPECT_PERCENT faster than the rest is reported. This only backs up the car's own tire pressure
readings; it is never shown on the driving screen and never affects control.
"""

import math

MIN_SPEED = 15.0  # m/s (about 34 mph)
MAX_SPEED = 35.0
MAX_STEER_DEG = 3.0  # straight road only: wheels on the outside of a curve turn faster
MAX_ACCEL = 0.3  # m/s^2; steady speed, no wheel slip from braking or accelerating
TAU_S = 120.0  # smoothing time
CHECK_MIN_S = 300.0  # 5 minutes of steady straight driving per drive before a result
SUSPECT_PERCENT = 1.0
WHEELS = ("frontLeft", "frontRight", "rearLeft", "rearRight")


class WheelTireCheck:
  def __init__(self):
    self.ratios = [1.0] * len(WHEELS)
    self.sampled_s = 0.0

  def update(self, dt: float, *, v_ego: float, wheel_speeds, steering_angle_deg: float, a_ego: float,
             braking: bool) -> None:
    if dt <= 0 or braking or not MIN_SPEED <= v_ego <= MAX_SPEED or abs(steering_angle_deg) > MAX_STEER_DEG or \
       abs(a_ego) > MAX_ACCEL:
      return
    speeds = [float(wheel_speeds.fl), float(wheel_speeds.fr), float(wheel_speeds.rl), float(wheel_speeds.rr)]
    if not all(math.isfinite(speed) and speed > 0 for speed in speeds):
      return
    mean = sum(speeds) / len(speeds)
    alpha = min(1.0, dt / TAU_S) if self.sampled_s >= TAU_S else dt / max(self.sampled_s + dt, dt)
    self.ratios = [ratio + alpha * (speed / mean - ratio) for ratio, speed in zip(self.ratios, speeds, strict=True)]
    self.sampled_s += dt

  def result(self) -> dict | None:
    """None until checked; then each wheel's percent faster than the others and the suspect wheel, if any."""
    if self.sampled_s < CHECK_MIN_S:
      return None
    percents = []
    for ratio in self.ratios:
      others = (sum(self.ratios) - ratio) / (len(self.ratios) - 1)
      percents.append(round((ratio / others - 1) * 100, 1))
    fastest = max(range(len(WHEELS)), key=lambda index: percents[index])
    return {'percentFaster': percents, 'suspect': WHEELS[fastest] if percents[fastest] >= SUSPECT_PERCENT else None}
