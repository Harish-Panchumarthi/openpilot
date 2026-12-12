"""Low-speed "Turn Exceeds Steering Limit" warning for torque-steered cars.

openpilot's steering-saturation check only runs above 10 m/s (22 mph), so in roundabouts
and tight turns at 5-20 mph the steering can sit at its maximum allowed torque for seconds,
turn less than planned, and never warn. This watches the same signals below that speed and
raises the existing steerSaturated warning. Advisory only: it never changes steering.
"""
from dataclasses import dataclass

MIN_SPEED = 2.0             # m/s, below this the turn is a crawl and the driver is already steering
MAX_SPEED = 10.0            # m/s, from here openpilot's own saturation check takes over
OUTPUT_AT_LIMIT = 0.98      # share of the maximum allowed torque
UNDERSHOOT_RATIO = 1.2      # desired / actual lateral acceleration, as openpilot's own check
MIN_DESIRED_LAT_ACCEL = 1.0  # m/s^2, a real turn rather than lane keeping
HOLD_S = 0.5                # must last this long before warning


@dataclass
class LowSpeedSaturation:
  dt: float
  held_s: float = 0.0

  def update(self, *, active: bool, torque_control: bool, v_ego: float, output: float,
             desired_lat_accel: float, actual_lat_accel: float, steering_pressed: bool, driver_torque: float) -> bool:
    """True while the steering has been at its torque limit and short of the planned turn for HOLD_S.

    A driver helping the turn does not silence it (that is when it is needed most); a driver
    steering against openpilot (choosing a wider line) does. Driver torque and the torque command
    share the car's sign convention, the same one the safety code's driver-override limits use.
    """
    opposing = steering_pressed and driver_torque * output < 0
    saturated = (active and torque_control and not opposing and
                 MIN_SPEED <= v_ego < MAX_SPEED and abs(output) >= OUTPUT_AT_LIMIT and
                 abs(desired_lat_accel) > MIN_DESIRED_LAT_ACCEL and
                 abs(desired_lat_accel) > UNDERSHOOT_RATIO * abs(actual_lat_accel))
    # Torque sign conventions differ by car, so direction is not compared; unwinding a turn is
    # excluded anyway because the car is then turning more than planned, not less.
    self.held_s = min(self.held_s + self.dt, HOLD_S) if saturated else 0.0
    return self.held_s >= HOLD_S - 1e-6
