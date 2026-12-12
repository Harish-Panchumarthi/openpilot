"""Route lane guidance and blind-spot prompts around turns. Advisory only: never steers or brakes.

Lane guidance: before a right turn, exit, ramp or fork (or a left ramp/fork at highway speed, where
the lanes to the left run the same way), while the model sees a usable lane on that side, prompt
"Move Right" with the distance. The driver's turn signal is the go-ahead; the existing automatic
lane change then moves over with its own blind-spot and lane checks. Left turns on surface roads
are not prompted: a "lane" to the left there can be oncoming traffic.

Blind spots: a signalled turn at turning speed does not start while the blind spot on that side is
occupied (navigation/intent.py); this says why ("Turn Held"). If the blind spot on the turn side
fills once the wheel is already turned, it warns urgently instead of cancelling, since
straightening mid-intersection is worse than finishing the turn.
"""
from dataclasses import dataclass
import math

TURN_SPEED_MAX = 9.0         # m/s (20 mph): signalled turns, not lane changes
TURNING_ANGLE_DEG = 45.0     # steering wheel turned this far into the signalled side counts as turning
GUIDE_MIN_M = 60.0           # closer than this the maneuver is happening; no prompt
GUIDE_MIN_LOOKAHEAD_M = 300.0
GUIDE_LOOKAHEAD_S = 30.0     # prompt when the maneuver is about this many seconds away (at least GUIDE_MIN_LOOKAHEAD_M)
GUIDE_SECOND_PROMPT_M = 200.0
GUIDE_SHOW_S = 6.0
HIGHWAY_SPEED = 20.0         # m/s (45 mph): lanes to the left run the same way

RIGHT_WORDS = frozenset(('right', 'slightright', 'sharpright'))
LEFT_WORDS = frozenset(('left', 'slightleft', 'sharpleft'))
RIGHT_KINDS = frozenset(('turn', 'endofroad', 'ramp', 'onramp', 'offramp', 'exit', 'fork'))
LEFT_KINDS = frozenset(('ramp', 'onramp', 'offramp', 'exit', 'fork'))


def _word(value) -> str:
  return str(value or '').replace(' ', '').replace('_', '').replace('-', '').lower()


def guidance_side(maneuver_type, maneuver_modifier, v_ego: float) -> int:
  """+1 to move right, -1 to move left, 0 for no lane guidance."""
  kind, modifier = _word(maneuver_type), _word(maneuver_modifier)
  if modifier in RIGHT_WORDS and kind in RIGHT_KINDS:
    return 1
  if modifier in LEFT_WORDS and kind in LEFT_KINDS and v_ego >= HIGHWAY_SPEED:
    return -1
  return 0


def guidance_window(distance_m: float, v_ego: float) -> bool:
  if not math.isfinite(distance_m) or not math.isfinite(v_ego):
    return False
  return GUIDE_MIN_M <= distance_m <= max(GUIDE_MIN_LOOKAHEAD_M, max(v_ego, 0.0) * GUIDE_LOOKAHEAD_S)


def distance_text(distance_m: float, metric: bool) -> str:
  if metric:
    return f"{max(50, round(distance_m / 50) * 50)} m" if distance_m < 950 else f"{distance_m / 1000:.1f} km"
  feet = distance_m * 3.28084
  return f"{max(50, round(feet / 50) * 50)} ft" if feet < 0.1 * 5280 else f"{distance_m / 1609.344:.1f} mi"


def guidance_title(maneuver_type, side: int, distance_m: float, metric: bool) -> str:
  kind = _word(maneuver_type)
  what = "Exit" if kind in ('exit', 'offramp', 'ramp', 'onramp') else "Fork" if kind == 'fork' else "Turn"
  return f"{what} {'Right' if side > 0 else 'Left'} in {distance_text(distance_m, metric)}"


@dataclass
class LaneGuidance:
  """Shows a short prompt when a maneuver first comes into range and again at GUIDE_SECOND_PROMPT_M."""
  key: tuple | None = None
  stage: int = 0
  shown_s: float = 0.0

  def update(self, dt: float, *, enabled: bool, key, maneuver_type, maneuver_modifier, distance_m: float,
             v_ego: float, lane_open: dict, signaling_side: int, lane_change_active: bool) -> int:
    """Side (+1 right, -1 left) to prompt now, else 0. lane_open maps side -> usable lane there."""
    if key != self.key:
      self.key, self.stage, self.shown_s = key, 0, 0.0
    side = guidance_side(maneuver_type, maneuver_modifier, v_ego) if enabled else 0
    if (not side or not guidance_window(distance_m, v_ego) or not lane_open.get(side, False) or
        signaling_side == side or lane_change_active):
      return 0
    wanted = 2 if distance_m <= GUIDE_SECOND_PROMPT_M else 1
    if wanted > self.stage:
      self.stage, self.shown_s = wanted, 0.0
    if self.shown_s >= GUIDE_SHOW_S - 1e-6:  # float steps
      return 0
    self.shown_s += dt
    return side


def turn_side(left_blinker: bool, right_blinker: bool) -> int:
  """-1 left, +1 right, 0 none or hazards."""
  if left_blinker and not right_blinker:
    return -1
  if right_blinker and not left_blinker:
    return 1
  return 0


def blindspot_prompt(*, lateral_active: bool, automatic_turns: bool, v_ego: float, left_blinker: bool,
                     right_blinker: bool, left_blindspot: bool, right_blindspot: bool,
                     steering_angle_deg: float) -> str | None:
  """'held' when a signalled turn waits for an occupied blind spot, 'during' when the blind spot on
  the turn side fills with the wheel already turned that way, else None.
  steering_angle_deg follows openpilot's convention: positive is left."""
  side = turn_side(left_blinker, right_blinker)
  if not lateral_active or not side or not math.isfinite(v_ego) or not 0.0 < v_ego < TURN_SPEED_MAX:
    return None
  occupied = left_blindspot if side < 0 else right_blindspot
  if not occupied:
    return None
  angle = float(steering_angle_deg) if math.isfinite(steering_angle_deg) else 0.0
  turning = (angle >= TURNING_ANGLE_DEG) if side < 0 else (angle <= -TURNING_ANGLE_DEG)
  if turning:
    return 'during'
  return 'held' if automatic_turns else None
