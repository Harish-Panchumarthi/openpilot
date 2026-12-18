"""Break reminder: after long continuous driving, suggest a rest stop.

A reminder only. It does not change driver monitoring, its thresholds or its alerts in any way.
Driving time counts while the car is moving; a stop of STOP_RESET_S or longer (a real break) starts over.
"""

FIRST_REMINDER_S = 2 * 3600.0
REPEAT_S = 3600.0
MOVING_MPS = 1.0
STOP_RESET_S = 15 * 60.0
MAX_STEP_S = 0.1


class BreakReminder:
  def __init__(self):
    self.driving_s = 0.0
    self.stopped_s = 0.0
    self.next_s = FIRST_REMINDER_S

  def update(self, dt: float, *, v_ego: float) -> int:
    """Whole hours driven on the update a reminder should show, else 0."""
    dt = min(max(dt, 0.0), MAX_STEP_S)
    if v_ego < MOVING_MPS:
      self.stopped_s += dt
      if self.stopped_s >= STOP_RESET_S:
        self.driving_s, self.next_s = 0.0, FIRST_REMINDER_S
      return 0
    self.stopped_s = 0.0
    self.driving_s += dt
    if self.driving_s < self.next_s:
      return 0
    self.next_s += REPEAT_S
    return int(self.driving_s // 3600)
