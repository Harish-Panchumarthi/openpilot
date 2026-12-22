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
Stop sign ahead (opt-in, StockStopSignAlerts): on factory cruise, when the camera stop-sign model has
confirmed a sign and its estimated range is inside the comfortable stopping distance at the current
speed with no car stopped before it, it tells the driver to brake. Enabling it starts the vision
process (extra processing) on factory cruise; openpilot-longitudinal cars are unaffected.
Manual stop (ManualStopAlerts, default on): whenever StarPilot is not controlling speed (openpilot
off, lane centering only, or the car's own cruise), the same light detector runs; when the stop it
sees is inside the comfortable stopping distance and the car is decelerating at less than
MANUAL_STOP_DECEL_FRACTION of what stopping at the line needs, it tells the driver to brake. The
driving model has no light colour: a yellow light shows up only when the model plans to stop for it.
At most one factory-cruise warning shows at a time: Stop Sign / Brake to Stop, then Traffic Stopped,
then Sharp Curve.
Navigation: while route guidance has a lane-dependent maneuver (turn, ramp, fork, exit, roundabout,
arrival) within NAV_MANEUVER_SUPPRESS_M, passing and return-to-right suggestions stay quiet; the driver
needs to position for the maneuver, not change lanes for speed.
Route lane guidance (RouteLaneGuidance, default on): before a right turn, exit, ramp or fork with a usable
lane on that side, "Turn Right in 0.3 mi - Move Right"; the driver's signal starts the automatic lane change.
Blind spot at turns: "Turn Held" when a signalled automatic turn waits for an occupied blind spot, and an
urgent "Blind Spot - Check Mirror" when the turn-side blind spot fills with the wheel already turned.
See navigation/route_prompts.py.
"""

import math

from openpilot.common.constants import CV
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available
from openpilot.starpilot.navigation.route_prompts import LaneGuidance, blindspot_prompt, guidance_title, turn_side
from openpilot.starpilot.saved_source import read_saved

PASSING_EVENT = 'passingSuggestion'
RETURN_RIGHT_EVENT = 'returnRightSuggestion'
PARKING_EVENT = 'parkingObstacle'
BRAKE_TO_STOP_EVENT = 'brakeToStop'
SHARP_CURVE_EVENT = 'sharpCurve'
TRAFFIC_STOPPED_EVENT = 'trafficStopped'
STOP_SIGN_EVENT = 'stopSignAhead'
MANUAL_STOP_EVENT = 'manualStopAhead'
REAR_BELT_EVENT = 'rearBeltUnbuckled'  # opt-in (RearSeatBeltAlerts); see rear_belt.py
ROUTE_LANE_EVENT = 'routeLaneGuidance'
TURN_HELD_EVENT = 'turnHeldBlindspot'
TURN_BLINDSPOT_EVENT = 'turnBlindspot'
LANE_ENDS_EVENT = 'laneEnds'
MERGING_EVENT = 'mergingTraffic'
BREAK_EVENT = 'breakReminder'
SLIPPERY_EVENT = 'slipperyRoad'
HIGH_BEAM_EVENT = 'dimHighBeams'
AUTO_HOLD_EVENT = 'autoHoldGo'
COLLISION_EVENT = 'collisionAheadDisengaged'  # warning only, while openpilot is not engaged
TIRE_EVENT = 'lowTirePressure'
TUNE_UPDATED_EVENT = 'steeringTuneUpdated'  # Auto Learn auto-applied a repeated finding while parked
TUNE_NOTICE_S = 6.0
EVENT_TYPES = (PASSING_EVENT, RETURN_RIGHT_EVENT, PARKING_EVENT, BRAKE_TO_STOP_EVENT, SHARP_CURVE_EVENT,
               TRAFFIC_STOPPED_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT,
                    REAR_BELT_EVENT, ROUTE_LANE_EVENT, TURN_HELD_EVENT, TURN_BLINDSPOT_EVENT, TUNE_UPDATED_EVENT, LANE_ENDS_EVENT,
               MERGING_EVENT, BREAK_EVENT, SLIPPERY_EVENT, HIGH_BEAM_EVENT, AUTO_HOLD_EVENT, COLLISION_EVENT, TIRE_EVENT)
# Held (not one-shot) alerts: selfdrived clears these as soon as they are no longer returned.
HELD_EVENT_TYPES = (PARKING_EVENT, BRAKE_TO_STOP_EVENT, SHARP_CURVE_EVENT, TRAFFIC_STOPPED_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT,
                    REAR_BELT_EVENT, ROUTE_LANE_EVENT, TURN_HELD_EVENT, TURN_BLINDSPOT_EVENT, COLLISION_EVENT)

PASSING_KEY = 'PassingAssist'
PARKING_KEY = 'ParkingSensorAlerts'
BRAKE_TO_STOP_KEY = 'BrakeToStopAlerts'
SHARP_CURVE_KEY = 'SharpCurveAlerts'
TRAFFIC_STOPPED_KEY = 'TrafficStoppedAlerts'
REAR_BELT_KEY = 'RearSeatBeltAlerts'  # default off
MANUAL_STOP_KEY = 'ManualStopAlerts'  # default on: light ahead while StarPilot is not controlling speed
STOP_SIGN_KEY = 'StockStopSignAlerts'  # default off: runs the camera stop-sign model on factory cruise
ROUTE_LANE_KEY = 'RouteLaneGuidance'  # default on: lane positioning prompts during route guidance
TURN_INITIATION_KEY = 'AutomaticTurnInitiation'
METRIC_KEY = 'IsMetric'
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
# Held alerts follow conditions that can waver for a frame or two (the stop detector, a lead at the edge
# of range). A held alert stays at least ALERT_MIN_ON_NS once shown and clears only after its condition
# has been gone for ALERT_OFF_DELAY_NS, so the banner (and the follow indicator it hides) never blinks.
ALERT_MIN_ON_NS = 1_500_000_000
ALERT_OFF_DELAY_NS = 600_000_000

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
# Manual stop: a driver already braking at this fraction of the deceleration needed to stop at the
# line is handling it; anything less (including not braking at all) gets the warning.
MANUAL_STOP_DECEL_FRACTION = 0.8
MANUAL_STOP_MIN_DISTANCE_M = 1.0  # floor for the required-deceleration estimate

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

# Stop sign ahead on factory cruise (camera stop-sign model, opt-in).
# A confirmed sign range is carried forward (minus the distance driven) this long between camera samples,
# so one unmatched frame does not flicker the warning; matches the producer's STOP_MAX_AGE_NS.
STOP_SIGN_HOLD_NS = 1_500_000_000

# Navigation maneuvers that quiet passing / return-to-right suggestions.
NAV_SERVICE = 'starpilotNavigation'
# 800 m is about 30 s at highway speed: enough to finish a pass, return and still reach the exit lane,
# so within this distance a lane change for speed works against the route.
NAV_MANEUVER_SUPPRESS_M = 800.0
NAV_MAX_AGE_NS = 3_000_000_000  # navigationd publishes at 1 Hz; older guidance is ignored
# Maneuver types (Mapbox vocabulary, spaces/underscores ignored) that do not need a particular lane.
NAV_PASSIVE_MANEUVERS = frozenset(('', 'continue', 'newname', 'depart', 'notification'))


class PassingAssist:
  def __init__(self):
    self.sustain = 0.0
    self.cooldown = 0.0

  def update(self, dt: float, *, enabled: bool, v_ego: float, target_speed: float, lead_present: bool,
             lead_distance: float, lead_speed: float, left_lane_open: bool, left_blindspot: bool,
             blinker_on: bool, lane_change_active: bool, maneuver_near: bool = False) -> bool:
    """Advance by dt seconds; True on the update a pass should be suggested.

    maneuver_near: a navigation maneuver needing a lane is close, so no pass is suggested."""
    self.cooldown = max(self.cooldown - dt, 0.0)
    # The driver acting on it (or changing lanes for any reason) starts a new cooldown.
    if blinker_on or lane_change_active:
      self.cooldown = PASSING_COOLDOWN
      self.sustain = 0.0
      return False

    slower_lead = (lead_present and 0.0 < lead_distance <= PASSING_MAX_LEAD_DISTANCE and
                   lead_speed < target_speed - PASSING_SPEED_DEFICIT)
    if not (enabled and slower_lead and v_ego >= PASSING_MIN_SPEED and left_lane_open and not left_blindspot and
            not maneuver_near):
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
             left_blinker: bool, right_blinker: bool, left_lane_change_active: bool, maneuver_near: bool = False) -> bool:
    """Advance by dt seconds; True on the update a return should be suggested.

    maneuver_near: a navigation maneuver needing a lane is close; the pending return is dropped and the
    driver positions for the maneuver instead."""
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
    if not enabled or right_blinker or maneuver_near:
      self.pending = False  # disengaged, the driver is already moving back, or a maneuver needs a lane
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


def manual_stop_needed(light: bool, v_ego: float, a_ego: float, stop_distance: float | None,
                       lead_distance: float | None = None) -> bool:
  """Whether a driver controlling speed is not slowing enough for a light ahead."""
  if not brake_to_stop_needed(light, v_ego, stop_distance, lead_distance):
    return False
  required = float(v_ego) ** 2 / (2.0 * max(float(stop_distance), MANUAL_STOP_MIN_DISTANCE_M))
  decel = -float(a_ego) if math.isfinite(float(a_ego)) else 0.0
  return decel < MANUAL_STOP_DECEL_FRACTION * required


def _maneuver_word(value) -> str:
  return str(value or '').replace(' ', '').replace('_', '').replace('-', '').lower()


def nav_maneuver_near(maneuver_type, maneuver_modifier, distance_m, limit_m: float = NAV_MANEUVER_SUPPRESS_M) -> bool:
  """Whether an upcoming maneuver needs a particular lane and is within limit_m."""
  kind = _maneuver_word(maneuver_type)
  if kind in NAV_PASSIVE_MANEUVERS or (kind == 'turn' and _maneuver_word(maneuver_modifier) in ('', 'straight')):
    return False
  try:
    distance_m = float(distance_m)
  except (TypeError, ValueError):
    return False
  return math.isfinite(distance_m) and 0.0 <= distance_m <= limit_m


def navigation_maneuver_near(sm, now_ns: int) -> bool:
  """Fresh route guidance has a lane-dependent maneuver close ahead. Missing, stale or idle
  navigation is simply False: navigation is optional and never blocks anything else."""
  from openpilot.starpilot.navigation.wire import navigation_state
  try:
    stamp = int(sm.logMonoTime[NAV_SERVICE])
    if not sm.valid[NAV_SERVICE] or not 0 < stamp <= now_ns <= stamp + NAV_MAX_AGE_NS:
      return False
    nav = navigation_state(sm[NAV_SERVICE])
    if nav is None or not nav.enabled or nav.status != 'guiding':
      return False
    instruction = nav.instruction
    return nav_maneuver_near(instruction.maneuverType, instruction.maneuverModifier, instruction.distanceMeters)
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return False


def navigation_instruction(sm, now_ns: int):
  """(session key, instruction) of fresh active route guidance, else None."""
  from openpilot.starpilot.navigation.wire import navigation_state
  try:
    stamp = int(sm.logMonoTime[NAV_SERVICE])
    if not sm.valid[NAV_SERVICE] or not 0 < stamp <= now_ns <= stamp + NAV_MAX_AGE_NS:
      return None
    nav = navigation_state(sm[NAV_SERVICE])
    if nav is None or not nav.enabled or nav.status != 'guiding':
      return None
    instruction = nav.instruction
    key = (str(nav.sessionId), int(nav.startedMonoTime), str(instruction.maneuverType),
           str(instruction.maneuverModifier), str(instruction.text))
    return key, instruction
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None


def stop_sign_distance_now(confirmed_ns: int, distance_m: float | None, v_ego: float, now_ns: int) -> float | None:
  """Range (m) to a confirmed stop sign now, carried forward from its camera sample; None if stale."""
  if not confirmed_ns or distance_m is None or not math.isfinite(float(distance_m)):
    return None
  age_ns = now_ns - confirmed_ns
  if not 0 <= age_ns <= STOP_SIGN_HOLD_NS:
    return None
  return float(distance_m) - max(float(v_ego), 0.0) * age_ns / 1e9


def stop_sign_brake_needed(distance_m: float | None, v_ego: float, lead_distance: float | None = None) -> bool:
  """Brake now for a confirmed stop sign: inside the comfortable stopping distance, no car stopped before it."""
  return brake_to_stop_needed(distance_m is not None, v_ego, distance_m, lead_distance)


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


def stock_cruise_warning(brake_to_stop: bool, traffic_stopped: bool, sharp_curve: bool,
                         stop_sign: bool = False) -> str | None:
  """The one factory-cruise warning to show, by priority. A confirmed stop sign and the model's
  stop share the top: both ask the driver to brake to a stop; the sign is the more specific text."""
  if stop_sign:
    return STOP_SIGN_EVENT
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
    self.lead_distance = None

  def reset(self):
    self.detector.reset()
    self.light = False
    self.horizon = None
    self.lead_distance = None

  def update(self, sm, CS, fingerprint: str, now_ns: int, *, manual: bool = False) -> bool:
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
      # Driving by hand, the gas pedal is ordinary driving, not an override of a planned stop.
      pedal_override=False if manual else bool(CS.gasPressed), model_tick_mono_s=stamp, model_should_stop=bool(model.action.shouldStop),
      model_desired_accel=float(model.action.desiredAcceleration)))
    # The detector answers once per model frame; keep the last answer between frames.
    if observation.light_detected is not None:
      self.light, self.horizon = observation.light_detected, horizon
    self.lead_distance = float(lead.dRel) if lead.present else None
    return brake_to_stop_needed(self.light, float(CS.vEgo), self.horizon, self.lead_distance)


class StockStopSignWatch:
  """Confirmed camera stop signs (slcVisionObservation) for factory-cruise cars."""
  def __init__(self):
    from openpilot.starpilot.speed_limits.vision.stop_observation import StopConfirmation
    self.confirmation = StopConfirmation()
    self.confirmed_ns = 0
    self.distance_m = None

  def reset(self):
    self.confirmation.reset()
    self.confirmed_ns = 0
    self.distance_m = None

  @staticmethod
  def _boot_offset_ns() -> int | None:
    from openpilot.starpilot.speed_limits.vision.observation import clock_pair_ns
    try:
      pair = clock_pair_ns()
    except (AttributeError, OSError):
      return None
    return None if pair is None else pair[1] - pair[0]

  def update(self, sm, CS, now_ns: int) -> bool:
    try:
      offset = self._boot_offset_ns()
      drive_id = int(sm['deviceState'].startedMonoTime)
      if offset is None:
        self.reset()
        return False
      confirmed = self.confirmation.observe_message(sm, now_ns=now_ns, now_boot_ns=now_ns + offset, drive_id=drive_id)
      if confirmed and self.confirmation.distance_m is not None:
        self.confirmed_ns, self.distance_m = int(confirmed), float(self.confirmation.distance_m)
      v_ego = float(CS.vEgo)
      lead = sm['radarState'].leadOne
      lead_distance = float(lead.dRel) if lead.present else None
      return stop_sign_brake_needed(stop_sign_distance_now(self.confirmed_ns, self.distance_m, v_ego, now_ns),
                                    v_ego, lead_distance)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      # The opt-in sign source is optional: its failure never takes the other prompts down.
      self.reset()
      return False


# Road heads-ups the driver sees for themselves when watching the road: shown only when the driver
# monitoring camera does not see an attentive driver. Safety and system alerts (parking obstacle, blind
# spot at a turn, the car's and openpilot's collision warnings) are never held back.
ATTENTION_GATED = frozenset((BRAKE_TO_STOP_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT, TRAFFIC_STOPPED_EVENT,
                             SHARP_CURVE_EVENT, LANE_ENDS_EVENT, MERGING_EVENT, HIGH_BEAM_EVENT, AUTO_HOLD_EVENT))
STOP_EVENTS = frozenset((BRAKE_TO_STOP_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT))
ATTENTIVE_AWARENESS_PERCENT = 95  # the camera's awareness drops while the driver looks away
LATE_STOP_DECEL = 3.0  # m/s^2: a stop this hard to make still warns an attentive driver


def driver_attentive(sm) -> bool:
  """True only while the driver camera sees the driver's face, looking at the road. Unknown is not attentive."""
  try:
    if not (sm.seen['driverMonitoringState'] and sm.valid['driverMonitoringState']):
      return False
    dm = sm['driverMonitoringState']
    if dm.activePolicy != 'vision':
      return False  # wheel-touch monitoring cannot tell where the driver looks
    vision = dm.visionPolicyState
    return bool(vision.faceDetected and not vision.isDistracted and vision.awarenessPercent >= ATTENTIVE_AWARENESS_PERCENT)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def late_stop(v_ego: float, distance_m: float | None) -> bool:
  """Stopping before the line now needs at least LATE_STOP_DECEL."""
  if distance_m is None or not math.isfinite(distance_m) or not math.isfinite(v_ego) or v_ego <= 0:
    return False
  return v_ego ** 2 / (2.0 * max(distance_m, 1.0)) >= LATE_STOP_DECEL


def attention_filter(alerts: list, attentive: bool, stop_is_late: bool) -> list:
  """Drop road heads-ups for an attentive driver, except a stop that is already late."""
  if not attentive:
    return alerts
  return [alert for alert in alerts if getattr(alert, 'event_type', None) not in ATTENTION_GATED or
          (alert.event_type in STOP_EVENTS and stop_is_late)]


def _alert(text1, text2, size, audible, duration, alert_type, event_type, *, urgent=False):
  from openpilot.selfdrive.selfdrived.events import Alert, AlertStatus, Priority, VisualAlert
  alert = Alert(text1, text2, AlertStatus.critical if urgent else AlertStatus.normal, size,
                Priority.HIGH if urgent else Priority.LOW, VisualAlert.none, audible, duration)
  alert.alert_type, alert.event_type = alert_type, event_type
  return alert


class DriverPrompts:
  def __init__(self, params):
    self.params = params
    self.passing = PassingAssist()
    self.return_right = ReturnRightAssist()
    from openpilot.starpilot.lateral.lane_ending import LaneEndingWarning, merging_side
    self.lane_ending = LaneEndingWarning()
    self.merging = LaneEndingWarning(merging_side)
    from openpilot.starpilot.driver_break import BreakReminder
    self.break_reminder = BreakReminder()
    from openpilot.starpilot.vehicle_status import VehicleStatusRecorder
    self.vehicle_status = VehicleStatusRecorder()
    from openpilot.starpilot.driver_hints import AutoHoldHint, HighBeamReminder, HighwayGate
    from openpilot.starpilot.longitudinal.wet_road import WetHold
    from openpilot.starpilot.tire_check import WheelTireCheck
    self.highway = HighwayGate()
    self.high_beam = HighBeamReminder()
    self.auto_hold = AutoHoldHint()
    self.slippery = WetHold()
    self.was_slippery = False
    self.tire_check = WheelTireCheck()
    from openpilot.starpilot.car.hyundai.road_safety import CollisionWatch, TireAlert
    self.collision = CollisionWatch()
    self.tire_alert = TireAlert()
    self.vehicle_status_ns = 0
    self.last_ns = 0
    self.next_refresh_ns = 0
    self.passing_enabled = False
    self.parking_enabled = True
    self.brake_to_stop_enabled = True
    self.sharp_curve_enabled = True
    self.traffic_stopped_enabled = True
    self.stop_sign_enabled = False
    self.manual_stop_enabled = True
    self.rear_belt_enabled = False
    self.rear_belt = None
    self.stock_stop = None
    self.stock_stop_sign = None
    self.sharp_curve = SharpCurveWarning()
    self.traffic_stopped = TrafficStoppedWarning()
    self.route_lane_enabled = True
    self.automatic_turns = False
    self.metric = False
    self.lane_guidance = LaneGuidance()
    self.steady = {}  # event type -> (first shown ns, last wanted ns, alert)
    self.tune_notice_checked = False
    self.tune_notice_left = 0.0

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
    sign, sign_ok = read_saved(self.params, STOP_SIGN_KEY, 8)
    self.stop_sign_enabled = sign_ok and sign == b'1'  # default off: extra camera processing
    manual, manual_ok = read_saved(self.params, MANUAL_STOP_KEY, 8)
    self.manual_stop_enabled = not manual_ok or manual != b'0'  # default on
    rear, rear_ok = read_saved(self.params, REAR_BELT_KEY, 8)
    self.rear_belt_enabled = rear_ok and rear == b'1'  # default off: opt-in, applies after startup
    route, route_ok = read_saved(self.params, ROUTE_LANE_KEY, 8)
    self.route_lane_enabled = not route_ok or route != b'0'  # default on
    turns, turns_ok = read_saved(self.params, TURN_INITIATION_KEY, 8)
    self.automatic_turns = turns_ok and turns == b'1'
    metric, metric_ok = read_saved(self.params, METRIC_KEY, 8)
    self.metric = metric_ok and metric == b'1'

  def _tune_notice(self, dt: float, engaged: bool):
    """Once per drive, after the first engagement: Auto Learn changed the steering tune while parked."""
    from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert
    if engaged and not self.tune_notice_checked:
      self.tune_notice_checked = True
      from openpilot.starpilot.galaxy.flm_auto_apply import take_notice
      from openpilot.starpilot.storage import starpilot_storage_root
      try:
        storage = starpilot_storage_root()
      except (OSError, ValueError):
        storage = None
      if storage is not None and take_notice(storage) is not None:
        self.tune_notice_left = TUNE_NOTICE_S
    if self.tune_notice_left <= 0.0:
      return None
    self.tune_notice_left -= dt
    return _alert("Steering Tune Updated", "Auto Learn applied a repeated finding - Undo in Galaxy", AlertSize.mid,
                  AudibleAlert.none, .2, f"{TUNE_UPDATED_EVENT}/warning", TUNE_UPDATED_EVENT)

  def _turn_alerts(self, sm, CS, dt: float, *, engaged: bool, now_ns: int) -> list:
    """Blind-spot prompts at signalled turns and route lane guidance. Advisory only."""
    from openpilot.cereal import log
    from openpilot.selfdrive.selfdrived.events import Alert, AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert
    alerts = []
    lateral_active = bool(engaged and sm.valid['carControl'] and sm['carControl'].latActive)
    left, right = bool(CS.leftBlinker), bool(CS.rightBlinker)
    side = turn_side(left, right)
    word = "Left" if side < 0 else "Right"
    prompt = blindspot_prompt(
      lateral_active=lateral_active, automatic_turns=self.automatic_turns, v_ego=float(CS.vEgo),
      left_blinker=left, right_blinker=right, left_blindspot=bool(CS.leftBlindspot),
      right_blindspot=bool(CS.rightBlindspot), steering_angle_deg=float(CS.steeringAngleDeg))
    if prompt == 'during':
      alert = Alert("Blind Spot - Check Mirror", f"Vehicle on the {word}", AlertStatus.userPrompt, AlertSize.mid,
                    Priority.MID, VisualAlert.none, AudibleAlert.warningSoft, .2)
      alert.alert_type, alert.event_type = f"{TURN_BLINDSPOT_EVENT}/warning", TURN_BLINDSPOT_EVENT
      alerts.append(alert)
    elif prompt == 'held':
      alerts.append(_alert("Turn Held", f"Blind Spot Occupied - Check {word}", AlertSize.mid, AudibleAlert.none, .2,
                           f"{TURN_HELD_EVENT}/warning", TURN_HELD_EVENT))

    route = navigation_instruction(sm, now_ns) if self.route_lane_enabled else None
    model_ok = sm.valid['modelV2']
    if route is None or not model_ok:
      self.lane_guidance.update(dt, enabled=False, key=None, maneuver_type='', maneuver_modifier='',
                                distance_m=math.nan, v_ego=0.0, lane_open={}, signaling_side=0,
                                lane_change_active=False)
      return alerts
    key, instruction = route
    model = sm['modelV2']
    distance = float(instruction.distanceMeters)
    guide = self.lane_guidance.update(
      dt, enabled=engaged, key=key, maneuver_type=instruction.maneuverType,
      maneuver_modifier=instruction.maneuverModifier, distance_m=distance, v_ego=float(CS.vEgo),
      lane_open={1: adjacent_lane_available(model, 1, MIN_LANE_CHANGE_WIDTH_M),
                 -1: adjacent_lane_available(model, -1, MIN_LANE_CHANGE_WIDTH_M)},
      signaling_side=side, lane_change_active=model.meta.laneChangeState != log.LaneChangeState.off)
    if guide:
      move = "Right" if guide > 0 else "Left"
      alerts.append(_alert(guidance_title(instruction.maneuverType, guide, distance, self.metric),
                           f"Move {move} - Signal {move} to Change Lanes", AlertSize.mid, AudibleAlert.prompt, .2,
                           f"{ROUTE_LANE_EVENT}/warning", ROUTE_LANE_EVENT))
    return alerts

  def _rear_belt_alert(self, sm, CS, dt: float, now_ns: int):
    """Rear seat belt that was buckled this trip came undone (opt-in; advisory only)."""
    from opendbc.car.structs import car
    from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert
    from openpilot.starpilot.car.hyundai.rear_belt import MESSAGE_MAX_AGE_NS, RearBeltMonitor, seat_text
    if not self.rear_belt_enabled:
      self.rear_belt = None
      return None
    if self.rear_belt is None:
      self.rear_belt = RearBeltMonitor()
    state = sm['starpilotCarState'] if sm.seen['starpilotCarState'] else None
    age_ns = now_ns - int(sm.logMonoTime['starpilotCarState'])
    available = bool(state is not None and 0 <= age_ns <= MESSAGE_MAX_AGE_NS and state.rearBeltsAvailable and
                     CS.canValid and not CS.canTimeout)
    gear = CS.gearShifter
    seats = self.rear_belt.update(
      dt, available=available, driver_latched=not bool(CS.seatbeltUnlatched),
      driver_code=int(state.driverBeltIndicator) if available else 0,
      rear_codes=tuple(int(code) for code in state.rearBeltIndicators) if available else (),
      forward_gear=gear not in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse,
                                car.CarState.GearShifter.neutral),
      park=gear == car.CarState.GearShifter.park)
    if not seats:
      return None
    return _alert("Rear Seat Belt Unbuckled", seat_text(seats), AlertSize.mid, AudibleAlert.promptRepeat, .2,
                  f"{REAR_BELT_EVENT}/warning", REAR_BELT_EVENT)

  @staticmethod
  def _car_extras(sm, now_ns: int):
    """The latest starpilotCarState when it carries fresh high-beam/IMU/posted-limit data, else None."""
    try:
      if not sm.seen['starpilotCarState']:
        return None
      state = sm['starpilotCarState']
      age_ns = now_ns - int(sm.logMonoTime['starpilotCarState'])
      return state if 0 <= age_ns <= PARKING_MESSAGE_MAX_AGE_NS and bool(state.carExtrasAvailable) else None
    except (AttributeError, KeyError, TypeError, ValueError):
      return None

  def _car_hints(self, sm, CS, dt: float, extras, *, cp, now_ns: int) -> list:
    """Slippery road, high beams and Auto Hold prompts, and the wheel-speed tire check. Advisory only."""
    from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert
    alerts = []
    try:
      self.tire_check.update(dt, v_ego=float(CS.vEgo), wheel_speeds=CS.wheelSpeeds,
                             steering_angle_deg=float(CS.steeringAngleDeg), a_ego=float(CS.aEgo),
                             braking=bool(CS.brakePressed))
      slippery = cp is not None and self.slippery.update(cp, sm, now_ns, CS) and self.slippery.slippery
      if slippery and not self.was_slippery:
        alerts.append(_alert("Slippery Road", "Traction Control Acted - Extra Gap and Slower Curves On", AlertSize.mid,
                             AudibleAlert.prompt, PROMPT_DURATION, f"{SLIPPERY_EVENT}/warning", SLIPPERY_EVENT))
      self.was_slippery = bool(slippery)
      lead = sm['radarState'].leadOne if sm.valid['radarState'] else None
      lead_present = bool(lead is not None and lead.present)
      lead_distance = float(lead.dRel) if lead_present else 0.0
      if self.high_beam.update(dt, high_beam=bool(extras is not None and extras.highBeam), v_ego=float(CS.vEgo),
                               lead_present=lead_present, lead_distance=lead_distance):
        alerts.append(_alert("Dim High Beams", "Car Ahead", AlertSize.mid, AudibleAlert.prompt, PROMPT_DURATION,
                             f"{HIGH_BEAM_EVENT}/warning", HIGH_BEAM_EVENT))
      if self.auto_hold.update(dt, hold_active=bool(CS.brakeHoldActive), standstill=bool(CS.standstill),
                               lead_present=lead_present, lead_distance=lead_distance):
        alerts.append(_alert("Auto Hold On", "Car Ahead Moved - Press Gas to Go", AlertSize.mid, AudibleAlert.prompt,
                             PROMPT_DURATION, f"{AUTO_HOLD_EVENT}/warning", AUTO_HOLD_EVENT))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      pass  # these hints are independent of the other prompts
    return alerts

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
      try:
        lead = sm['radarState'].leadOne if sm.valid['radarState'] else None
        watching = (not engaged and CS.canValid and not CS.canTimeout and lead is not None and
                    CS.gearShifter == car.CarState.GearShifter.drive)
        if self.collision.update(dt, watching=watching, v_ego=float(CS.vEgo), a_ego=float(CS.aEgo),
                                 lead_present=bool(lead is not None and lead.present), lead_radar=bool(lead is not None and lead.radar),
                                 lead_distance=float(lead.dRel) if lead is not None else 0.0,
                                 lead_rel_speed=float(lead.vRel) if lead is not None else 0.0,
                                 lead_prob=float(lead.modelProb) if lead is not None else 0.0):
          alerts.append(_alert("BRAKE!", "Vehicle Ahead Closing Fast", AlertSize.full, AudibleAlert.warningImmediate, .2,
                               f"{COLLISION_EVENT}/permanent", COLLISION_EVENT, urgent=True))
      except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        self.collision.reset()
      extras = self._car_extras(sm, now_ns)
      highway = self.highway.update(dt, v_ego=float(CS.vEgo), posted_limit=float(extras.postedSpeedLimit) if extras else 0.0)
      if self.passing_enabled and highway and sm.valid['modelV2'] and sm.valid['radarState'] and CS.canValid and not CS.canTimeout:
        model, lead = sm['modelV2'], sm['radarState'].leadOne
        meta = model.meta
        lane_change_active = meta.laneChangeState != log.LaneChangeState.off
        left_change = (meta.laneChangeDirection == log.LaneChangeDirection.left and
                       meta.laneChangeState in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing))
        set_speed = float(CS.vCruise) * CV.KPH_TO_MS if 0 < CS.vCruise < 255 else 0.0
        maneuver_near = navigation_maneuver_near(sm, now_ns)
        if self.passing.update(
            dt, enabled=engaged, v_ego=float(CS.vEgo), target_speed=set_speed, lead_present=bool(lead.present),
            lead_distance=float(lead.dRel), lead_speed=float(lead.vLead),
            left_lane_open=adjacent_lane_available(model, -1, MIN_LANE_CHANGE_WIDTH_M),
            left_blindspot=bool(CS.leftBlindspot), blinker_on=bool(CS.leftBlinker or CS.rightBlinker),
            lane_change_active=lane_change_active, maneuver_near=maneuver_near):
          alerts.append(_alert("Slower Vehicle Ahead", "Left Lane Clear - Signal Left to Pass", AlertSize.mid,
                               AudibleAlert.prompt, PROMPT_DURATION, f"{PASSING_EVENT}/warning", PASSING_EVENT))
        if self.return_right.update(
            dt, enabled=engaged, v_ego=float(CS.vEgo),
            right_lane_open=adjacent_lane_available(model, 1, MIN_LANE_CHANGE_WIDTH_M),
            right_blindspot=bool(CS.rightBlindspot), left_blinker=bool(CS.leftBlinker),
            right_blinker=bool(CS.rightBlinker), left_lane_change_active=left_change, maneuver_near=maneuver_near):
          alerts.append(_alert("Vehicle Passed", "Right Lane Clear - Signal Right to Move Back", AlertSize.mid,
                               AudibleAlert.prompt, PROMPT_DURATION, f"{RETURN_RIGHT_EVENT}/warning", RETURN_RIGHT_EVENT))
      try:
        ends = merging = 0
        if sm.valid['modelV2']:
          lane_inputs = {'enabled': bool(engaged and highway and CS.canValid and not CS.canTimeout), 'model': sm['modelV2'],
                         'v_ego': float(CS.vEgo), 'signaling': bool(CS.leftBlinker or CS.rightBlinker),
                         'lane_change_active': sm['modelV2'].meta.laneChangeState != log.LaneChangeState.off}
          ends = self.lane_ending.update(dt, **lane_inputs)
          merging = self.merging.update(dt, **lane_inputs)
      except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        ends = merging = 0  # the lane warnings are independent of the other prompts
      if now_ns - self.vehicle_status_ns >= 1_000_000_000:
        # Tires and wipers for the StarPilot app only; saved at most every 10 s.
        tire_dt = (now_ns - self.vehicle_status_ns) / 1e9 if self.vehicle_status_ns else 0.0
        self.vehicle_status_ns = now_ns
        try:
          from openpilot.starpilot.vehicle_status import snapshot
          fresh = (sm.seen['starpilotCarState'] and sm.valid['starpilotCarState'] and
                   0 <= now_ns - int(sm.logMonoTime['starpilotCarState']) <= 2_000_000_000)
          tires = (snapshot(sm['starpilotCarState']) or {}).get('tires') if fresh else None
          tire_text = self.tire_alert.update(min(tire_dt, 5.0), tires)
          if tire_text:
            alerts.append(_alert("Low Tire Pressure", tire_text, AlertSize.mid, AudibleAlert.prompt, PROMPT_DURATION * 2,
                                 f"{TIRE_EVENT}/warning", TIRE_EVENT))
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
          pass
        try:
          self.vehicle_status.update(sm, now_ns, self.tire_check.result())
        except Exception:
          pass
      alerts.extend(self._car_hints(sm, CS, dt, extras, cp=cp, now_ns=now_ns))
      try:
        hours = self.break_reminder.update(dt, v_ego=float(CS.vEgo))
      except (TypeError, ValueError, OverflowError):
        hours = 0
      if hours:
        alerts.append(_alert("Time for a Break?", f"Driving for {hours} hour{'s' if hours != 1 else ''} - Consider a Rest Stop",
                             AlertSize.mid, AudibleAlert.prompt, PROMPT_DURATION, f"{BREAK_EVENT}/warning", BREAK_EVENT))
      if merging in (-1, 1) and ends not in (-1, 1):
        side = "Right" if merging > 0 else "Left"
        alerts.append(_alert("Merging Traffic Ahead", f"Lane Joins From the {side} - Watch for Cars", AlertSize.mid,
                             AudibleAlert.prompt, PROMPT_DURATION, f"{MERGING_EVENT}/warning", MERGING_EVENT))
      if ends in (-1, 1):
        merge = "Left" if ends > 0 else "Right"
        alerts.append(_alert("Lane Ends Ahead", f"Merge {merge} When Clear - Signal {merge}", AlertSize.mid,
                             AudibleAlert.prompt, PROMPT_DURATION, f"{LANE_ENDS_EVENT}/warning", LANE_ENDS_EVENT))

      parking_age_ns = now_ns - int(sm.logMonoTime['starpilotCarState'])
      if self.parking_enabled and sm.seen['starpilotCarState'] and 0 <= parking_age_ns <= PARKING_MESSAGE_MAX_AGE_NS:
        state = sm['starpilotCarState']
        levels = list(state.parkingSensorLevels)
        reverse = CS.gearShifter == car.CarState.GearShifter.reverse
        if parking_obstacle_active(bool(state.parkingSensorsAvailable), levels, float(CS.vEgo), reverse):
          # Visual only: the car's own parking sensors already beep.
          alerts.append(_alert("Obstacle Close", ", ".join(parking_close_zones(levels)[:2]), AlertSize.mid,
                               AudibleAlert.none, .2, f"{PARKING_EVENT}/permanent", PARKING_EVENT))
      try:
        alerts.extend(self._turn_alerts(sm, CS, dt, engaged=engaged, now_ns=now_ns))
      except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        pass  # turn prompts are independent of the other prompts
      try:
        notice = self._tune_notice(dt, engaged)
      except (AttributeError, KeyError, TypeError, ValueError, OSError):
        notice = None
      if notice is not None:
        alerts.append(notice)
      rear_alert = self._rear_belt_alert(sm, CS, dt, now_ns)
      if rear_alert is not None:
        alerts.append(rear_alert)
      stock_cruise = (cp is not None and not cp.openpilotLongitudinalControl and engaged and
                       bool(CS.cruiseState.enabled) and CS.canValid and not CS.canTimeout)
      # The driver controls speed: openpilot is off, steering only (lane centering), or the car's own
      # cruise is on without StarPilot. StarPilot cannot brake for a light here, so it can only warn.
      speed_by_driver = (cp is not None and not stock_cruise and CS.canValid and not CS.canTimeout and
                         not (engaged and cp.openpilotLongitudinalControl and bool(CS.cruiseState.enabled)) and
                         CS.gearShifter not in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse))
      brake_to_stop = manual_stop = False
      watch_stop = (self.brake_to_stop_enabled and stock_cruise) or (self.manual_stop_enabled and speed_by_driver)
      if watch_stop and sm.valid['modelV2'] and sm.valid['radarState']:
        if self.stock_stop is None:
          self.stock_stop = StockStopWatch()
        needed = self.stock_stop.update(sm, CS, str(cp.carFingerprint), now_ns, manual=speed_by_driver)
        if stock_cruise:
          brake_to_stop = needed
        else:
          manual_stop = manual_stop_needed(self.stock_stop.light, float(CS.vEgo), float(CS.aEgo),
                                           self.stock_stop.horizon, self.stock_stop.lead_distance)
      elif self.stock_stop is not None:
        self.stock_stop.reset()
      stop_sign = False
      if self.stop_sign_enabled and stock_cruise and sm.valid['radarState']:
        if self.stock_stop_sign is None:
          self.stock_stop_sign = StockStopSignWatch()
        stop_sign = self.stock_stop_sign.update(sm, CS, now_ns)
      elif self.stock_stop_sign is not None:
        self.stock_stop_sign.reset()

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

      if manual_stop:
        alerts.append(_alert("Stop Ahead", "Slow Down - Brake to Stop", AlertSize.mid, AudibleAlert.promptRepeat, .2,
                             f"{MANUAL_STOP_EVENT}/warning", MANUAL_STOP_EVENT))

      # One factory-cruise warning at a time, by priority.
      shown = stock_cruise_warning(brake_to_stop, traffic_stopped, sharp_curve, stop_sign)
      if shown == STOP_SIGN_EVENT:
        alerts.append(_alert("Stop Sign Ahead", "Brake to Stop", AlertSize.mid, AudibleAlert.promptRepeat, .2,
                             f"{STOP_SIGN_EVENT}/warning", STOP_SIGN_EVENT))
      elif shown == BRAKE_TO_STOP_EVENT:
        alerts.append(_alert("Stop Ahead", "Brake to Stop", AlertSize.mid, AudibleAlert.promptRepeat, .2,
                             f"{BRAKE_TO_STOP_EVENT}/warning", BRAKE_TO_STOP_EVENT))
      elif shown == TRAFFIC_STOPPED_EVENT:
        alerts.append(_alert("Traffic Stopped Ahead", "Be Ready to Brake", AlertSize.mid, AudibleAlert.prompt, .2,
                             f"{TRAFFIC_STOPPED_EVENT}/warning", TRAFFIC_STOPPED_EVENT))
      elif shown == SHARP_CURVE_EVENT:
        alerts.append(_alert("Sharp Curve Ahead", "Slow Down", AlertSize.mid, AudibleAlert.prompt, .2,
                             f"{SHARP_CURVE_EVENT}/warning", SHARP_CURVE_EVENT))
      distances = []
      if self.stock_stop is not None and self.stock_stop.light and self.stock_stop.horizon is not None:
        distances.append(float(self.stock_stop.horizon))
      if self.stock_stop_sign is not None:
        sign = stop_sign_distance_now(self.stock_stop_sign.confirmed_ns, self.stock_stop_sign.distance_m, v_ego, now_ns)
        if sign is not None:
          distances.append(sign)
      alerts = attention_filter(alerts, driver_attentive(sm), late_stop(v_ego, min(distances) if distances else None))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return []
    return self._steady(alerts, now_ns)

  def _steady(self, alerts: list, now_ns: int) -> list:
    """Hold each held alert for a minimum time and clear it only after a short quiet period."""
    wanted = {alert.event_type: alert for alert in alerts if getattr(alert, "event_type", None) in HELD_EVENT_TYPES}
    for event, alert in wanted.items():
      previous = self.steady.get(event)
      first = previous[0] if previous is not None and 0 <= now_ns - previous[1] <= ALERT_OFF_DELAY_NS else now_ns
      self.steady[event] = (first, now_ns, alert)
    steady = list(alerts)
    for event, (first, last, alert) in list(self.steady.items()):
      if event in wanted:
        continue
      if 0 <= now_ns - last <= ALERT_OFF_DELAY_NS or 0 <= now_ns - first <= ALERT_MIN_ON_NS:
        steady.append(alert)
      else:
        del self.steady[event]
    return steady
