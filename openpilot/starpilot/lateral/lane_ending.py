"""Lane ending ahead: the camera sees the car's own lane narrow to nothing (a lane drop or a merge).

Advisory only. It never steers or signals: the driver merges, and the turn signal then starts the usual
lane change (blind spot, lane width and the other checks still apply).

The car's lane is bounded by its two lane lines, or by a road edge where one comes inside them. The lane
must be a normal width just ahead and both lines clearly painted; somewhere between LOOK_MIN_M and a few
seconds of travel ahead it must narrow below ENDED_WIDTH_M, for SUSTAIN_S in a row. The side whose boundary
moves in more is the side that ends, so the driver is asked to merge the other way.
"""

from openpilot.starpilot.lateral.adjacent_lane_evidence import _at, _points

MIN_SPEED = 11.0  # m/s, about 25 mph: below this, lane drops are intersections and turn bays
MIN_LINE_PROB = 0.5
NEAR_M = 10.0
NEAR_MIN_WIDTH_M = 2.8
ENDED_WIDTH_M = 1.5
LOOK_MIN_M = 30.0
LOOK_S = 8.0
LOOK_MAX_M = 160.0
STEP_M = 5.0
SUSTAIN_S = 1.5
COOLDOWN_S = 60.0
MAX_STEP_S = 0.1


def _bounds(lines, edges, x):
  left, right = lines
  left_y, right_y = _at(left, x), _at(right, x)
  left_edge, right_edge = edges
  if left_edge is not None:
    left_y = max(left_y, _at(left_edge, x))
  if right_edge is not None:
    right_y = min(right_y, _at(right_edge, x))
  return left_y, right_y


def ending_side(model, v_ego: float) -> int:
  """-1 when the left side closes in, 1 when the right side does, 0 when the lane continues or is unclear."""
  try:
    if v_ego < MIN_SPEED or len(model.laneLines) < 4 or len(model.laneLineProbs) < 4:
      return 0
    if min(float(model.laneLineProbs[1]), float(model.laneLineProbs[2])) < MIN_LINE_PROB:
      return 0
    left, right = _points(model.laneLines[1]), _points(model.laneLines[2])
    if left is None or right is None:
      return 0
    edges = (_points(model.roadEdges[0]) if len(model.roadEdges) > 0 else None,
             _points(model.roadEdges[1]) if len(model.roadEdges) > 1 else None)
  except (AttributeError, IndexError, TypeError, ValueError):
    return 0

  lines = (left, right)
  near_left, near_right = _bounds(lines, edges, NEAR_M)
  if near_right - near_left < NEAR_MIN_WIDTH_M:
    return 0
  reach = min(LOOK_MAX_M, max(LOOK_MIN_M + STEP_M, v_ego * LOOK_S))
  x = LOOK_MIN_M
  while x <= reach:
    far_left, far_right = _bounds(lines, edges, x)
    if far_right - far_left < ENDED_WIDTH_M:
      left_in, right_in = far_left - near_left, near_right - far_right
      return 1 if right_in >= left_in else -1
    x += STEP_M
  return 0


class LaneEndingWarning:
  def __init__(self):
    self.sustain = 0.0
    self.side = 0
    self.cooldown = 0.0

  def update(self, dt: float, *, enabled: bool, model, v_ego: float, signaling: bool, lane_change_active: bool) -> int:
    """Side that ends (-1 left, 1 right) on the update a warning should show, else 0."""
    dt = min(max(dt, 0.0), MAX_STEP_S)
    self.cooldown = max(self.cooldown - dt, 0.0)
    if signaling or lane_change_active:
      # The driver is already moving over.
      self.sustain, self.side = 0.0, 0
      return 0
    side = ending_side(model, v_ego) if enabled else 0
    if side == 0 or side != self.side:
      self.sustain, self.side = 0.0, side
      return 0
    self.sustain += dt
    if self.sustain < SUSTAIN_S or self.cooldown > 0.0:
      return 0
    self.cooldown = COOLDOWN_S
    self.sustain = 0.0
    return side
