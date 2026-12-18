"""Driver hints from the car's own signals: highway gate, high-beam reminder and Auto Hold hint.

Advisory only. Nothing here steers, brakes, signals, switches lights or changes speed.

Highway gate: the lane-ending, merging and passing prompts are meant for highways. The head unit's
posted speed limit (starpilotCarState.postedSpeedLimit) decides; when the car does not report one,
the car's own speed does. A highway stays a highway for HIGHWAY_HOLD_S, so a slowdown in traffic does
not switch the prompts off and on.

High-beam reminder: the high beams are on and the camera sees a car ahead within HIGH_BEAM_LEAD_M.

Auto Hold hint: Auto Hold is holding the car at a stop and the car ahead has pulled away.
"""

from openpilot.common.constants import CV

HIGHWAY_POSTED_LIMIT = 50 * CV.MPH_TO_MS  # posted 50 mph (80 km/h) or more
HIGHWAY_SPEED = 45 * CV.MPH_TO_MS  # without a posted limit
HIGHWAY_HOLD_S = 60.0

HIGH_BEAM_MIN_SPEED = 8.0  # m/s
HIGH_BEAM_LEAD_M = 150.0
HIGH_BEAM_SUSTAIN_S = 1.0
HIGH_BEAM_COOLDOWN_S = 60.0

AUTO_HOLD_MIN_STOP_S = 2.0
AUTO_HOLD_PULL_AWAY_M = 4.0  # the car ahead is this much farther than where it stopped
AUTO_HOLD_SUSTAIN_S = 1.0


class HighwayGate:
  def __init__(self):
    self.left_s = 0.0

  def update(self, dt: float, *, v_ego: float, posted_limit: float) -> bool:
    if posted_limit > 0:
      highway_now = posted_limit >= HIGHWAY_POSTED_LIMIT - 0.1
    else:
      highway_now = v_ego >= HIGHWAY_SPEED
    if highway_now:
      self.left_s = HIGHWAY_HOLD_S
    elif posted_limit > 0:
      self.left_s = 0.0  # the posted limit says this is not a highway: no hold
    else:
      self.left_s = max(0.0, self.left_s - dt)
    return self.left_s > 0.0


class HighBeamReminder:
  """True once when the high beams are on with a car ahead; again only after a cooldown or a fresh switch-on."""

  def __init__(self):
    self.close_s = 0.0
    self.cooldown_s = 0.0
    self.shown = False

  def update(self, dt: float, *, high_beam: bool, v_ego: float, lead_present: bool, lead_distance: float) -> bool:
    self.cooldown_s = max(0.0, self.cooldown_s - dt)
    if not high_beam:
      self.close_s, self.shown = 0.0, False  # switching back to high beams re-arms the reminder
      return False
    close = v_ego >= HIGH_BEAM_MIN_SPEED and lead_present and 0 < lead_distance <= HIGH_BEAM_LEAD_M
    self.close_s = self.close_s + dt if close else 0.0
    if self.close_s < HIGH_BEAM_SUSTAIN_S or (self.shown and self.cooldown_s > 0.0):
      return False
    self.shown, self.cooldown_s, self.close_s = True, HIGH_BEAM_COOLDOWN_S, 0.0
    return True


class AutoHoldHint:
  """True once per stop: Auto Hold is holding and the car ahead pulled away."""

  def __init__(self):
    self.stopped_s = 0.0
    self.stop_distance = None
    self.saw_lead = False
    self.away_s = 0.0
    self.shown = False

  def reset(self):
    self.__init__()

  def update(self, dt: float, *, hold_active: bool, standstill: bool, lead_present: bool, lead_distance: float) -> bool:
    if not (hold_active and standstill):
      self.reset()
      return False
    self.stopped_s += dt
    if lead_present and lead_distance > 0:
      self.saw_lead = True
      self.stop_distance = lead_distance if self.stop_distance is None else min(self.stop_distance, lead_distance)
      away = lead_distance - self.stop_distance >= AUTO_HOLD_PULL_AWAY_M
    else:
      away = self.saw_lead  # the car ahead drove out of view
    self.away_s = self.away_s + dt if away else 0.0
    if self.shown or self.stopped_s < AUTO_HOLD_MIN_STOP_S or self.away_s < AUTO_HOLD_SUSTAIN_S:
      return False
    self.shown = True
    return True
