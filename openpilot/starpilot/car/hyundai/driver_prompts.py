"""Driver prompts: passing assist, return-to-right and factory parking sensor alerts.

Prompts only. Nothing here steers, signals, presses a button or changes speed: the driver
acts on a suggestion with the turn signal (Automatic Lane Changes may then complete it),
and the parking alert only repeats what the car's own sensors report.

Passing assist: a slower lead has held the car well below its set speed for a while and
the left lane looks open. Return-to-right: after a left lane change, the passed vehicle
has cleared the right blind spot (or enough time has gone by) and the right lane is open.
Parking obstacle: a factory ultrasonic zone (PAS11) reads close while reversing or creeping.
"""

from openpilot.common.constants import CV
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available
from openpilot.starpilot.saved_source import read_saved

PASSING_EVENT = 'passingSuggestion'
RETURN_RIGHT_EVENT = 'returnRightSuggestion'
PARKING_EVENT = 'parkingObstacle'
EVENT_TYPES = (PASSING_EVENT, RETURN_RIGHT_EVENT, PARKING_EVENT)

PASSING_KEY = 'PassingAssist'
PARKING_KEY = 'ParkingSensorAlerts'
PREFERENCE_REFRESH_NS = 1_000_000_000
MAX_STEP_S = 0.1  # a longer gap between updates is a pause, not elapsed driving

# Passing assist.
PASSING_MIN_SPEED = 40 * CV.MPH_TO_MS
PASSING_SPEED_DEFICIT = 5 * CV.MPH_TO_MS  # the lead must hold us this far below the set speed
PASSING_MAX_LEAD_DISTANCE = 100.0  # m
PASSING_SUSTAIN_TIME = 8.0  # s the condition must hold before prompting
PASSING_COOLDOWN = 45.0  # s between prompts

# Return-to-right after a pass.
RETURN_MIN_DELAY = 5.0  # s after the left lane change before suggesting a return
RETURN_CLEAR_TIME = 3.0  # s the right blind spot must stay clear
RETURN_FALLBACK_TIME = 15.0  # s; return without having seen the passed vehicle in the blind spot
RETURN_TIMEOUT = 90.0  # s; stop watching after this

PROMPT_DURATION = 4.0  # s an advisory stays on screen

# Factory parking sensors (PAS11 zone display stages: 0 = clear, higher = closer).
PARKING_ZONE_NAMES = ("Front Left", "Front Center", "Front Right", "Rear Left", "Rear Center", "Rear Right")
PARKING_CLOSE_LEVEL = 3
PARKING_ALERT_MAX_SPEED = 3.0  # m/s


class PassingAssist:
  def __init__(self):
    self.sustain = 0.0
    self.cooldown = 0.0

  def update(self, dt: float, *, enabled: bool, v_ego: float, target_speed: float, lead_present: bool,
             lead_distance: float, lead_speed: float, left_lane_open: bool, left_blindspot: bool,
             blinker_on: bool, lane_change_active: bool) -> bool:
    """Advance by dt seconds; True on the update a pass should be suggested."""
    self.cooldown = max(self.cooldown - dt, 0.0)
    # The driver acting on it (or changing lanes for any reason) starts a new cooldown.
    if blinker_on or lane_change_active:
      self.cooldown = PASSING_COOLDOWN
      self.sustain = 0.0
      return False

    slower_lead = (lead_present and 0.0 < lead_distance <= PASSING_MAX_LEAD_DISTANCE and
                   lead_speed < target_speed - PASSING_SPEED_DEFICIT)
    if not (enabled and slower_lead and v_ego >= PASSING_MIN_SPEED and left_lane_open and not left_blindspot):
      self.sustain = 0.0
      return False

    self.sustain += dt
    if self.sustain < PASSING_SUSTAIN_TIME or self.cooldown > 0.0:
      return False
    self.cooldown = PASSING_COOLDOWN
    self.sustain = 0.0
    return True


class ReturnRightAssist:
  def __init__(self):
    self.pending = False
    self.in_left_change = False
    self.elapsed = 0.0
    self.clear = 0.0
    self.saw_right_vehicle = False

  def update(self, dt: float, *, enabled: bool, v_ego: float, right_lane_open: bool, right_blindspot: bool,
             left_blinker: bool, right_blinker: bool, left_lane_change_active: bool) -> bool:
    """Advance by dt seconds; True on the update a return should be suggested."""
    if left_lane_change_active:
      self.in_left_change = True
      self.pending = False
      return False
    if self.in_left_change:
      # The left lane change just finished: start watching for the passed vehicle.
      self.in_left_change = False
      self.pending = True
      self.elapsed = self.clear = 0.0
      self.saw_right_vehicle = False

    if not self.pending:
      return False
    if not enabled or right_blinker:
      self.pending = False  # disengaged, or the driver is already moving back
      return False

    self.elapsed += dt
    if self.elapsed > RETURN_TIMEOUT:
      self.pending = False
      return False
    if right_blindspot:
      self.saw_right_vehicle = True
      self.clear = 0.0
      return False
    self.clear += dt

    if left_blinker or self.elapsed < RETURN_MIN_DELAY:
      return False
    passed = self.clear >= RETURN_CLEAR_TIME and (self.saw_right_vehicle or self.elapsed >= RETURN_FALLBACK_TIME)
    if not (right_lane_open and v_ego >= PASSING_MIN_SPEED and passed):
      return False
    self.pending = False
    return True


def parking_close_zones(levels, close_level: int = PARKING_CLOSE_LEVEL) -> list[str]:
  """Names of parking sensor zones at or above close_level, closest first."""
  zones = [(int(level), name) for level, name in zip(levels, PARKING_ZONE_NAMES, strict=False) if int(level) >= close_level]
  return [name for _, name in sorted(zones, key=lambda zone: -zone[0])]


def parking_obstacle_active(available: bool, levels, v_ego: float, reverse: bool) -> bool:
  """Show the parking obstacle alert: moving slowly (or reversing) with a zone close."""
  if not available or not (reverse or v_ego <= PARKING_ALERT_MAX_SPEED):
    return False
  return bool(parking_close_zones(levels))


def _alert(text1, text2, size, audible, duration, alert_type, event_type):
  from openpilot.selfdrive.selfdrived.events import Alert, AlertStatus, Priority, VisualAlert
  alert = Alert(text1, text2, AlertStatus.normal, size, Priority.LOW, VisualAlert.none, audible, duration)
  alert.alert_type, alert.event_type = alert_type, event_type
  return alert


class DriverPrompts:
  def __init__(self, params):
    self.params = params
    self.passing = PassingAssist()
    self.return_right = ReturnRightAssist()
    self.last_ns = 0
    self.next_refresh_ns = 0
    self.passing_enabled = False
    self.parking_enabled = True

  def _preferences(self, now_ns: int) -> None:
    if now_ns < self.next_refresh_ns:
      return
    self.next_refresh_ns = now_ns + PREFERENCE_REFRESH_NS
    passing, passing_ok = read_saved(self.params, PASSING_KEY, 8)
    parking, parking_ok = read_saved(self.params, PARKING_KEY, 8)
    self.passing_enabled = passing_ok and passing == b'1'
    self.parking_enabled = not parking_ok or parking != b'0'  # default on

  def update(self, sm, CS, *, engaged: bool, now_ns: int) -> list:
    """Advisory alerts for this update; never affects control."""
    from opendbc.car.structs import car
    from openpilot.cereal import log
    from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert
    self._preferences(now_ns)
    dt = min(max((now_ns - self.last_ns) / 1e9, 0.0), MAX_STEP_S) if self.last_ns else 0.0
    self.last_ns = now_ns
    alerts = []
    try:
      if self.passing_enabled and sm.valid['modelV2'] and sm.valid['radarState'] and CS.canValid and not CS.canTimeout:
        model, lead = sm['modelV2'], sm['radarState'].leadOne
        meta = model.meta
        lane_change_active = meta.laneChangeState != log.LaneChangeState.off
        left_change = (meta.laneChangeDirection == log.LaneChangeDirection.left and
                       meta.laneChangeState in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing))
        set_speed = float(CS.vCruise) * CV.KPH_TO_MS if 0 < CS.vCruise < 255 else 0.0
        if self.passing.update(
            dt, enabled=engaged, v_ego=float(CS.vEgo), target_speed=set_speed, lead_present=bool(lead.present),
            lead_distance=float(lead.dRel), lead_speed=float(lead.vLead),
            left_lane_open=adjacent_lane_available(model, -1, MIN_LANE_CHANGE_WIDTH_M),
            left_blindspot=bool(CS.leftBlindspot), blinker_on=bool(CS.leftBlinker or CS.rightBlinker),
            lane_change_active=lane_change_active):
          alerts.append(_alert("Slower Vehicle Ahead", "Left Lane Clear - Signal Left to Pass", AlertSize.mid,
                               AudibleAlert.prompt, PROMPT_DURATION, f"{PASSING_EVENT}/warning", PASSING_EVENT))
        if self.return_right.update(
            dt, enabled=engaged, v_ego=float(CS.vEgo),
            right_lane_open=adjacent_lane_available(model, 1, MIN_LANE_CHANGE_WIDTH_M),
            right_blindspot=bool(CS.rightBlindspot), left_blinker=bool(CS.leftBlinker),
            right_blinker=bool(CS.rightBlinker), left_lane_change_active=left_change):
          alerts.append(_alert("Vehicle Passed", "Right Lane Clear - Signal Right to Move Back", AlertSize.mid,
                               AudibleAlert.prompt, PROMPT_DURATION, f"{RETURN_RIGHT_EVENT}/warning", RETURN_RIGHT_EVENT))

      if self.parking_enabled and sm.seen['starpilotCarState']:
        state = sm['starpilotCarState']
        levels = list(state.parkingSensorLevels)
        reverse = CS.gearShifter == car.CarState.GearShifter.reverse
        if parking_obstacle_active(bool(state.parkingSensorsAvailable), levels, float(CS.vEgo), reverse):
          # Visual only: the car's own parking sensors already beep.
          alerts.append(_alert("Obstacle Close", ", ".join(parking_close_zones(levels)[:2]), AlertSize.mid,
                               AudibleAlert.none, .2, f"{PARKING_EVENT}/permanent", PARKING_EVENT))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return []
    return alerts
