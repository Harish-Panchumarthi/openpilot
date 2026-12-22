from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy, MINIMUM_SPEED_MPS

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class DesireHelper:
  def __init__(self, policy: LaneChangePolicy | None = None):
    self.policy = policy if policy is not None else LaneChangePolicy()
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_pocket = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.lane_change_performed = False
    self.desire = log.Desire.none
    self.pre_lane_change_timer = 0.0
    self.width_dip_used = False
    self.auto_signal_blocked = False
    self.last_signal_direction = LaneChangeDirection.none
    self.auto_status = "manualRequired"
    # A nudge while no lane was detected: kept while this signal stays on, so the change starts once a lane is.
    self.nudge_armed = False

  @property
  def auto_remaining_s(self) -> float:
    """Seconds until the automatic lane change starts, while it is counting down; 0 otherwise."""
    if self.lane_change_state != LaneChangeState.preLaneChange or self.auto_status != "waitingForDelay":
      return 0.0
    return max(0.0, self.policy.auto_delay_s - self.pre_lane_change_timer)

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def lane_change_speed(self):
    return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps,
               20 * CV.MPH_TO_MS if self.policy.turn_signal_guidance else 0.0)

  def waiting_for_lane(self, carstate):
    return (self.policy.enabled and carstate.vEgo >= self.lane_change_speed() and
            carstate.leftBlinker != carstate.rightBlinker and
            (self.lane_change_state == LaneChangeState.preLaneChange or
             (self.lane_change_state == LaneChangeState.off and not self.prev_one_blinker)))

  def pocket_lane_change_speed(self):
    # Turn-pocket mode (starpilot/lateral/turn_pocket.py): the signal means "into the pocket first", so the
    # 20 mph turn-signal-guidance floor does not apply; the driver's own minimum and 10 mph still do.
    from openpilot.starpilot.lateral.turn_pocket import POCKET_MIN_SPEED_MPS
    return max(MINIMUM_SPEED_MPS, self.policy.minimum_speed_mps, POCKET_MIN_SPEED_MPS)

  def update(self, carstate, lateral_active, lane_change_prob, *, auto_evidence=False, width_dip=False, engaged=False,
             navigation_turn=False, route_turn=False, lane_available=True, lane_pending=False, pocket=False):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    if not carstate.leftBlinker and not carstate.rightBlinker:
      self.lane_change_performed = False
      self.auto_signal_blocked = False
    signal_direction = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
    if self.policy.auto_lane_change and (carstate.leftBlinker or carstate.rightBlinker) and (
      not one_blinker or not lateral_active or not engaged or
      (self.last_signal_direction not in (LaneChangeDirection.none, signal_direction))):
      self.auto_signal_blocked = True
    if signal_direction != self.last_signal_direction:
      self.nudge_armed = False
    self.last_signal_direction = signal_direction
    self.auto_status = "manualRequired"
    # only count steering presses that start after engaging, so a wheel held through engage can't start a lane change
    self.steering_pressed = bool(lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed))
    self.prev_steering_pressed = bool(carstate.steeringPressed)
    below_lane_change_speed = v_ego < (self.pocket_lane_change_speed() if pocket else self.lane_change_speed())

    if not self.policy.enabled or not lateral_active or below_lane_change_speed or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self.pre_lane_change_timer = 0.0
    else:
      if navigation_turn and not route_turn and self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
        self.pre_lane_change_timer = 0.0
      # Turn-pocket mode starting under a signal that is already on counts as the signal's start: it begins after
      # the signal (it needs the pocket in view), and the signal alone below 20 mph would have meant a turn.
      fresh_signal = not self.prev_one_blinker or (pocket and not self.prev_pocket)
      if (self.lane_change_state == LaneChangeState.off and one_blinker and fresh_signal and
          not below_lane_change_speed and (route_turn or not navigation_turn) and not (self.policy.one_per_signal and self.lane_change_performed)):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.pre_lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))
        auto_allowed = self.policy.auto_lane_change and engaged and not blindspot_detected and not self.auto_signal_blocked
        # One valid-width dip can pause a countdown. A qualifying frame is still required to start.
        pause_for_width = auto_allowed and width_dip and self.pre_lane_change_timer > 0 and not self.width_dip_used
        if auto_allowed and auto_evidence:
          if self.pre_lane_change_timer == 0:
            self.width_dip_used = False
          self.pre_lane_change_timer += DT_MDL
        elif pause_for_width:
          self.width_dip_used = True
        else:
          self.pre_lane_change_timer = 0.0
        auto_ready = auto_allowed and auto_evidence and self.pre_lane_change_timer >= self.policy.auto_delay_s
        auto_waits = self.policy.auto_lane_change and engaged and not self.auto_signal_blocked
        # A nudge while the change can't start yet (no lane, or a car in the blind spot) is kept for this signal.
        if torque_applied and (not lane_available or blindspot_detected):
          self.nudge_armed = True
        if blindspot_detected:
          self.auto_status = "blindspotWaiting" if (self.nudge_armed or auto_waits) else "blindspotBlocked"
        elif self.policy.auto_lane_change and engaged:
          self.auto_status = "waitingForDelay" if auto_allowed and (auto_evidence or pause_for_width) else "laneUnavailable"
        # Tell the driver why a nudge is ignored instead of the usual "steer to confirm" prompt.
        # While a new signal's lane is still being confirmed, or the countdown is paused through one
        # width dip, keep quiet rather than flash "No Lane".
        if not blindspot_detected and not lane_available and not lane_pending and not auto_ready and not pause_for_width:
          self.auto_status = "noLaneWaiting" if (self.nudge_armed or auto_waits) else "noLane"
        if pocket and not blindspot_detected and not lane_available and not auto_ready:
          self.auto_status = "pocketAhead"  # turn-pocket mode: waiting for the pocket to open beside the car

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
        # No lane, no lane change: a driver nudge does not override this, since signaling toward a
        # shoulder or a turn-off would otherwise steer the car out of the road.
        elif (((torque_applied or self.nudge_armed) and lane_available) or auto_ready) and not blindspot_detected and \
            not (self.policy.one_per_signal and self.lane_change_performed):
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.pre_lane_change_timer = 0.0
          if self.policy.one_per_signal:
            self.lane_change_performed = True

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and not route_turn and not (self.policy.one_per_signal and self.lane_change_performed):
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active
    self.prev_pocket = bool(pocket and one_blinker and lateral_active)
    if self.lane_change_state != LaneChangeState.preLaneChange:
      self.nudge_armed = False

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
