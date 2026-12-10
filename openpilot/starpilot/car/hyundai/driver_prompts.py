"""Driver prompts: passing assist, return-to-right and factory parking sensor alerts.

Prompts only. Nothing here steers, signals, presses a button or changes speed: the driver
acts on a suggestion with the turn signal (Automatic Lane Changes may then complete it),
and the parking alert only repeats what the car's own sensors report.

Passing assist: a slower lead has held the car well below its set speed for a while and
the left lane looks open. Return-to-right: after a left lane change, the passed vehicle
has cleared the right blind spot (or enough time has gone by) and the right lane is open.
Parking obstacle: a factory ultrasonic zone (PAS11) reads close while reversing or creeping.
Brake to stop: on factory cruise (stock SCC), StarPilot cannot slow the car for a light, since
safety only admits RES and CANCEL presses there. When the stop-light detector sees a red
light with no car stopped ahead of the line, it tells the driver when to brake.
Sharp curve: on factory cruise, the car holds its set speed into a curve. When the model's
predicted path ahead would need more lateral acceleration than CURVE_LAT_ACCEL_TRIGGER at the
current speed, it asks the driver to slow down.
Traffic stopped: on factory cruise, an earlier and gentler heads-up than the car's own forward
collision warning when a radar lead ahead is stopped and is 4-8 s away at the current closing speed.
At most one factory-cruise warning shows at a time: Brake to Stop, then Traffic Stopped, then Sharp Curve.
"""

import math

from openpilot.common.constants import CV
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available
from openpilot.starpilot.saved_source import read_saved

PASSING_EVENT = 'passingSuggestion'
RETURN_RIGHT_EVENT = 'returnRightSuggestion'
PARKING_EVENT = 'parkingObstacle'
BRAKE_TO_STOP_EVENT = 'brakeToStop'
SHARP_CURVE_EVENT = 'sharpCurve'
TRAFFIC_STOPPED_EVENT = 'trafficStopped'
EVENT_TYPES = (PASSING_EVENT, RETURN_RIGHT_EVENT, PARKING_EVENT, BRAKE_TO_STOP_EVENT, SHARP_CURVE_EVENT,
               TRAFFIC_STOPPED_EVENT)
# Held (not one-shot) alerts: selfdrived clears these as soon as they are no longer returned.
HELD_EVENT_TYPES = (PARKING_EVENT, BRAKE_TO_STOP_EVENT, SHARP_CURVE_EVENT, TRAFFIC_STOPPED_EVENT)

PASSING_KEY = 'PassingAssist'
PARKING_KEY = 'ParkingSensorAlerts'
BRAKE_TO_STOP_KEY = 'BrakeToStopAlerts'
SHARP_CURVE_KEY = 'SharpCurveAlerts'
TRAFFIC_STOPPED_KEY = 'TrafficStoppedAlerts'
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
PARKING_MESSAGE_MAX_AGE_NS = 1_000_000_000  # an old starpilotCarState never keeps the alert up

# Brake to stop: the comfortable deceleration and reaction time the prompt leaves the driver.
BRAKE_TO_STOP_DECEL = 1.5  # m/s^2
BRAKE_TO_STOP_REACTION_TIME = 1.5  # s
BRAKE_TO_STOP_MIN_SPEED = 1.0  # m/s; below this the car is effectively stopped
BRAKE_TO_STOP_LEAD_MARGIN = 5.0  # m; a lead stopped before the line means stock SCC stops for it
BRAKE_TO_STOP_DETECTION_S = 8.0  # stop prediction horizon for the light detector

# Sharp curve on factory cruise. 2.5 m/s^2 is roughly where a curve stops feeling comfortable;
# below CURVE_LAT_ACCEL_CLEAR the warning ends (hysteresis).
CURVE_LAT_ACCEL_TRIGGER = 2.5  # m/s^2
CURVE_LAT_ACCEL_CLEAR = 2.0  # m/s^2
CURVE_LOOKAHEAD_S = 5.0  # s of predicted path considered
CURVE_MIN_SPEED = 40 * CV.KPH_TO_MS  # below this, curves are turns the driver is already handling
CURVE_SUSTAIN_S = 0.3  # s above the trigger before warning (one noisy model frame is not a curve)
CURVE_MAX_DISPLAY_S = 5.0  # s; a long curve does not keep the warning up
CURVE_COOLDOWN_S = 20.0  # s after a warning ends before another
MODEL_PATH_POINTS = 33

# Traffic stopped on factory cruise: earlier than the car's FCW, never inside its range.
TRAFFIC_STOPPED_LEAD_SPEED = 1.0  # m/s; a lead slower than this is stopped
TRAFFIC_STOPPED_MIN_SPEED = 8.0  # m/s
TRAFFIC_STOPPED_MIN_TTR = 4.0  # s; closer than this is FCW territory, so the prompt drops
TRAFFIC_STOPPED_MAX_TTR = 8.0  # s
TRAFFIC_STOPPED_HOLD_TTR = 9.0  # s; an active prompt holds out to here (hysteresis)
TRAFFIC_STOPPED_SUSTAIN_S = 0.3  # s
TRAFFIC_STOPPED_MAX_DISPLAY_S = 4.0  # s
TRAFFIC_STOPPED_COOLDOWN_S = 15.0  # s after a prompt ends before another
TRAFFIC_STOPPED_MIN_CLOSING = 0.5  # m/s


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


def brake_to_stop_distance(v_ego: float) -> float:
  """Distance (m) the driver needs to stop comfortably from v_ego, reaction included."""
  v_ego = max(float(v_ego), 0.0)
  return v_ego * BRAKE_TO_STOP_REACTION_TIME + (v_ego ** 2) / (2.0 * BRAKE_TO_STOP_DECEL)


def brake_to_stop_needed(light: bool, v_ego: float, stop_distance: float | None,
                         lead_distance: float | None = None) -> bool:
  """Whether the driver must brake now for a light stock SCC will not stop for."""
  if not light or stop_distance is None or v_ego < BRAKE_TO_STOP_MIN_SPEED:
    return False
  # A lead stopped short of the line: stock SCC stops behind it with its own radar.
  if lead_distance is not None and lead_distance < stop_distance + BRAKE_TO_STOP_LEAD_MARGIN:
    return False
  return max(float(stop_distance), 0.0) <= brake_to_stop_distance(v_ego)


def predicted_lateral_accel(model, v_ego: float, horizon_s: float = CURVE_LOOKAHEAD_S) -> float | None:
  """Largest |lateral acceleration| (m/s^2) along the model's predicted path within horizon_s if the
  car keeps v_ego (factory cruise does not slow for curves). None when the model output is unusable."""
  v_ego = float(v_ego)
  if not math.isfinite(v_ego) or v_ego < 0.0:
    return None
  try:
    rates, times, speeds = tuple(model.orientationRate.z), tuple(model.orientationRate.t), tuple(model.velocity.x)
  except (AttributeError, TypeError, ValueError):
    return None
  if not len(rates) == len(times) == len(speeds) == MODEL_PATH_POINTS:
    return None
  peak = 0.0
  for rate, t, v in zip(rates, times, speeds, strict=True):
    rate, t, v = float(rate), float(t), float(v)
    if not (math.isfinite(rate) and math.isfinite(t) and math.isfinite(v)):
      return None
    if t > horizon_s:
      break
    curvature = rate / max(v, 1.0)  # 1/m along the predicted path
    peak = max(peak, abs(curvature) * v_ego ** 2)
  return peak


class _HeldWarning:
  """Debounced warning that holds while active, ends after a display limit, then cools down."""
  SUSTAIN_S = MAX_DISPLAY_S = COOLDOWN_S = 0.0

  def __init__(self):
    self.active = False
    self.sustain = 0.0
    self.shown = 0.0
    self.cooldown = 0.0

  def reset(self) -> bool:
    if self.active:
      self.cooldown = self.COOLDOWN_S
    self.active = False
    self.sustain = self.shown = 0.0
    return False

  def _step(self, dt: float, *, eligible: bool, trigger: bool, hold: bool) -> bool:
    self.cooldown = max(self.cooldown - dt, 0.0)
    if not eligible:
      return self.reset()
    if self.active:
      self.shown += dt
      if not hold or self.shown >= self.MAX_DISPLAY_S:
        return self.reset()
      return True
    if not trigger or self.cooldown > 0.0:
      self.sustain = 0.0
      return False
    self.sustain += dt
    if self.sustain < self.SUSTAIN_S:
      return False
    self.active, self.shown = True, 0.0
    return True


class SharpCurveWarning(_HeldWarning):
  """Predicted lateral acceleration above the trigger, with hysteresis and a cooldown."""
  SUSTAIN_S, MAX_DISPLAY_S, COOLDOWN_S = CURVE_SUSTAIN_S, CURVE_MAX_DISPLAY_S, CURVE_COOLDOWN_S

  def update(self, dt: float, *, enabled: bool, v_ego: float, lat_accel: float | None, blinker_on: bool) -> bool:
    """Advance by dt seconds; True while the warning should show."""
    eligible = enabled and lat_accel is not None and v_ego >= CURVE_MIN_SPEED and not blinker_on
    return self._step(dt, eligible=eligible, trigger=eligible and lat_accel >= CURVE_LAT_ACCEL_TRIGGER,
                      hold=eligible and lat_accel >= CURVE_LAT_ACCEL_CLEAR)


def time_to_reach(lead_distance: float, v_ego: float, lead_speed: float) -> float | None:
  """Seconds until the gap to the lead closes at the current speeds; None if not closing."""
  closing = float(v_ego) - float(lead_speed)
  if closing < TRAFFIC_STOPPED_MIN_CLOSING or not float(lead_distance) > 0.0:
    return None
  return float(lead_distance) / closing


class TrafficStoppedWarning(_HeldWarning):
  """Gentle prompt for a stopped radar lead 4-8 s ahead, beyond the factory FCW's range."""
  SUSTAIN_S, MAX_DISPLAY_S, COOLDOWN_S = TRAFFIC_STOPPED_SUSTAIN_S, TRAFFIC_STOPPED_MAX_DISPLAY_S, TRAFFIC_STOPPED_COOLDOWN_S

  def update(self, dt: float, *, enabled: bool, v_ego: float, lead_present: bool, lead_radar: bool,
             lead_distance: float, lead_speed: float) -> bool:
    """Advance by dt seconds; True while the prompt should show."""
    stopped = lead_present and lead_radar and lead_speed < TRAFFIC_STOPPED_LEAD_SPEED
    ttr = time_to_reach(lead_distance, v_ego, lead_speed) if stopped else None
    # Inside TRAFFIC_STOPPED_MIN_TTR the factory FCW owns the situation: the prompt drops.
    eligible = enabled and ttr is not None and v_ego > TRAFFIC_STOPPED_MIN_SPEED and ttr >= TRAFFIC_STOPPED_MIN_TTR
    return self._step(dt, eligible=eligible, trigger=eligible and ttr <= TRAFFIC_STOPPED_MAX_TTR,
                      hold=eligible and ttr <= TRAFFIC_STOPPED_HOLD_TTR)


def stock_cruise_warning(brake_to_stop: bool, traffic_stopped: bool, sharp_curve: bool) -> str | None:
  """The one factory-cruise warning to show, by priority."""
  if brake_to_stop:
    return BRAKE_TO_STOP_EVENT
  if traffic_stopped:
    return TRAFFIC_STOPPED_EVENT
  if sharp_curve:
    return SHARP_CURVE_EVENT
  return None


class StockStopWatch:
  """Stop-light detection over the current model frame for factory-cruise cars."""
  def __init__(self):
    from openpilot.starpilot.conditional_mode.stop import StopLightDetector
    self.detector = StopLightDetector()
    self.light = False
    self.horizon = None

  def reset(self):
    self.detector.reset()
    self.light = False
    self.horizon = None

  def update(self, sm, CS, fingerprint: str, now_ns: int) -> bool:
    from openpilot.starpilot.conditional_mode.projection import _horizon
    from openpilot.starpilot.conditional_mode.stop import StopFrame, StopLead
    model, lead = sm['modelV2'], sm['radarState'].leadOne
    stamp = int(sm.logMonoTime['modelV2']) / 1e9
    horizon = _horizon(model)
    observation = self.detector.step(StopFrame(
      observed_mono_s=stamp, now_mono_s=now_ns / 1e9, speed_mps=float(CS.vEgo), model_horizon_m=horizon,
      model_stop_time_s=BRAKE_TO_STOP_DETECTION_S, traffic_mode=False, stop_sign_confirmed=False, forcing_stop=False,
      lead=StopLead(bool(lead.present), float(lead.dRel), float(lead.vLead), bool(lead.radar), float(lead.modelProb), False),
      standstill=bool(CS.standstill), left_blinker=bool(CS.leftBlinker), right_blinker=bool(CS.rightBlinker),
      steering_angle_deg=float(CS.steeringAngleDeg), driving_in_curve=False, car_fingerprint=fingerprint,
      pedal_override=bool(CS.gasPressed), model_tick_mono_s=stamp, model_should_stop=bool(model.action.shouldStop),
      model_desired_accel=float(model.action.desiredAcceleration)))
    # The detector answers once per model frame; keep the last answer between frames.
    if observation.light_detected is not None:
      self.light, self.horizon = observation.light_detected, horizon
    lead_distance = float(lead.dRel) if lead.present else None
    return brake_to_stop_needed(self.light, float(CS.vEgo), self.horizon, lead_distance)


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
    self.brake_to_stop_enabled = True
    self.sharp_curve_enabled = True
    self.traffic_stopped_enabled = True
    self.stock_stop = None
    self.sharp_curve = SharpCurveWarning()
    self.traffic_stopped = TrafficStoppedWarning()

  def _preferences(self, now_ns: int) -> None:
    if now_ns < self.next_refresh_ns:
      return
    self.next_refresh_ns = now_ns + PREFERENCE_REFRESH_NS
    passing, passing_ok = read_saved(self.params, PASSING_KEY, 8)
    parking, parking_ok = read_saved(self.params, PARKING_KEY, 8)
    brake, brake_ok = read_saved(self.params, BRAKE_TO_STOP_KEY, 8)
    self.passing_enabled = passing_ok and passing == b'1'
    self.parking_enabled = not parking_ok or parking != b'0'  # default on
    self.brake_to_stop_enabled = not brake_ok or brake != b'0'  # default on
    curve, curve_ok = read_saved(self.params, SHARP_CURVE_KEY, 8)
    traffic, traffic_ok = read_saved(self.params, TRAFFIC_STOPPED_KEY, 8)
    self.sharp_curve_enabled = not curve_ok or curve != b'0'  # default on
    self.traffic_stopped_enabled = not traffic_ok or traffic != b'0'  # default on

  def update(self, sm, CS, *, engaged: bool, now_ns: int, cp=None) -> list:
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

      parking_age_ns = now_ns - int(sm.logMonoTime['starpilotCarState'])
      if self.parking_enabled and sm.seen['starpilotCarState'] and 0 <= parking_age_ns <= PARKING_MESSAGE_MAX_AGE_NS:
        state = sm['starpilotCarState']
        levels = list(state.parkingSensorLevels)
        reverse = CS.gearShifter == car.CarState.GearShifter.reverse
        if parking_obstacle_active(bool(state.parkingSensorsAvailable), levels, float(CS.vEgo), reverse):
          # Visual only: the car's own parking sensors already beep.
          alerts.append(_alert("Obstacle Close", ", ".join(parking_close_zones(levels)[:2]), AlertSize.mid,
                               AudibleAlert.none, .2, f"{PARKING_EVENT}/permanent", PARKING_EVENT))
      stock_cruise = (cp is not None and not cp.openpilotLongitudinalControl and engaged and
                       bool(CS.cruiseState.enabled) and CS.canValid and not CS.canTimeout)
      brake_to_stop = False
      if self.brake_to_stop_enabled and stock_cruise and sm.valid['modelV2'] and sm.valid['radarState']:
        if self.stock_stop is None:
          self.stock_stop = StockStopWatch()
        brake_to_stop = self.stock_stop.update(sm, CS, str(cp.carFingerprint), now_ns)
      elif self.stock_stop is not None:
        self.stock_stop.reset()

      v_ego = float(CS.vEgo)
      if self.traffic_stopped_enabled and stock_cruise and sm.valid['radarState']:
        lead = sm['radarState'].leadOne
        traffic_stopped = self.traffic_stopped.update(
          dt, enabled=True, v_ego=v_ego, lead_present=bool(lead.present), lead_radar=bool(lead.radar),
          lead_distance=float(lead.dRel), lead_speed=float(lead.vLead))
      else:
        traffic_stopped = self.traffic_stopped.reset()
      if self.sharp_curve_enabled and stock_cruise and sm.valid['modelV2']:
        sharp_curve = self.sharp_curve.update(
          dt, enabled=True, v_ego=v_ego, lat_accel=predicted_lateral_accel(sm['modelV2'], v_ego),
          blinker_on=bool(CS.leftBlinker or CS.rightBlinker))
      else:
        sharp_curve = self.sharp_curve.reset()

      # One factory-cruise warning at a time, by priority.
      shown = stock_cruise_warning(brake_to_stop, traffic_stopped, sharp_curve)
      if shown == BRAKE_TO_STOP_EVENT:
        alerts.append(_alert("Red Light Ahead", "Brake to Stop", AlertSize.mid, AudibleAlert.promptRepeat, .2,
                             f"{BRAKE_TO_STOP_EVENT}/warning", BRAKE_TO_STOP_EVENT))
      elif shown == TRAFFIC_STOPPED_EVENT:
        alerts.append(_alert("Traffic Stopped Ahead", "Be Ready to Brake", AlertSize.mid, AudibleAlert.prompt, .2,
                             f"{TRAFFIC_STOPPED_EVENT}/warning", TRAFFIC_STOPPED_EVENT))
      elif shown == SHARP_CURVE_EVENT:
        alerts.append(_alert("Sharp Curve Ahead", "Slow Down", AlertSize.mid, AudibleAlert.prompt, .2,
                             f"{SHARP_CURVE_EVENT}/warning", SHARP_CURVE_EVENT))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return []
    return alerts
