"""Same-frame adjacent width for automatic lane changes."""

import bisect
import math
from enum import Enum, auto
from statistics import median

from openpilot.selfdrive.modeld.constants import ModelConstants

class LaneEvidence(Enum):
  UNAVAILABLE = auto()
  WIDTH_DIP = auto()  # a real lane, momentarily narrower than the minimum
  AVAILABLE = auto()


# Below this the model is not really seeing the outer line; its position is a guess.
FAINT_LINE_PROB = 0.2
FAINT_LINE_EDGE_MARGIN_M = 1.0  # road the edge must leave beyond a faint outer line
# Narrowest lane any lane change (automatic or driver-nudged) may start into.
MIN_LANE_CHANGE_WIDTH_M = 2.5
# Consecutive model frames (~0.3 s at 20 Hz) a lane must be seen before it counts as available.
LANE_AVAILABLE_CONFIRM_FRAMES = 6
# Only the road the lane change will use is measured: about four seconds of travel ahead. A turn lane
# that ends at the intersection 60 m away is still a lane; the far horizon is beyond it.
WINDOW_SECONDS = 4.0
WINDOW_MIN_M = 30.0
WINDOW_MAX_M = 100.0
WINDOW_UNKNOWN_SPEED_M = 100.0
WINDOW_START_M = 5.0
WINDOW_SAMPLES = 16
# A turn lane bounded by a curb instead of a painted outer line, at city speed only, with the
# dividing line clearly seen. Narrow strips stay shoulders; very wide ones are not one lane.
CURB_LANE_MAX_SPEED = 17.0  # m/s, about 38 mph
CURB_LANE_MIN_WIDTH_M = 3.0
CURB_LANE_MAX_WIDTH_M = 4.5
CURB_LANE_MIN_INNER_PROB = 0.5
CURB_LANE_MAX_EDGE_STD = 0.5
# A turn pocket that opens just ahead: the left-turn bay before an intersection, or a right-turn lane that
# branches off. Beside the car there is no lane yet, so the window median above never sees it. It counts once
# its full width is about to arrive, so the car waits in its lane with the signal on and moves over as the
# pocket opens, not across the taper or the line before it.
POCKET_MAX_SPEED = 20.0  # m/s, about 45 mph
POCKET_MIN_LINE_PROB = 0.5  # the dividing line and the pocket's outer line are both clearly painted
POCKET_LEAD_S = 1.5  # full width at most this far ahead in travel time (lateral motion starts slowly)
POCKET_LEAD_MIN_M = 10.0
POCKET_MIN_LENGTH_S = 2.5  # then full width for this long, so it is a lane and not a widening or an ending merge
POCKET_MIN_LENGTH_M = 30.0
POCKET_STEP_M = 2.0
POCKET_SEARCH_M = 100.0
POCKET_DETECT_M = 70.0  # how far ahead an opening pocket is recognized (turn-pocket mode, before it is reachable)


def _points(line):
  xs, ys = list(line.x), list(line.y)
  if (len(xs) != ModelConstants.IDX_N or len(ys) != ModelConstants.IDX_N or
      not all(math.isfinite(value) for value in xs + ys) or
      any(b <= a for a, b in zip(xs, xs[1:], strict=False))):
    return None
  return xs, ys


def _at(points, x):
  xs, ys = points
  if x <= xs[0]:
    return ys[0]
  if x >= xs[-1]:
    return ys[-1]
  index = bisect.bisect_left(xs, x)
  ratio = (x - xs[index - 1]) / (xs[index] - xs[index - 1])
  return ys[index - 1] + ratio * (ys[index] - ys[index - 1])


def _speed(model) -> float | None:
  try:
    speed = float(model.velocity.x[0])
  except (AttributeError, IndexError, TypeError, ValueError):
    return None
  return speed if math.isfinite(speed) and speed >= 0 else None


def _window_m(speed: float | None) -> float:
  if speed is None:
    return WINDOW_UNKNOWN_SPEED_M
  return min(WINDOW_MAX_M, max(WINDOW_MIN_M, speed * WINDOW_SECONDS))


def _opening_pocket(inner_points, outer_points, edge_points, speed: float, minimum_width_m: float,
                    reach_m: float | None = None) -> float | None:
  """Distance at which a lane that is too narrow beside the car reaches full width and then stays that way.

  None unless it opens within `reach_m` (default: about 1.5 s of travel) and is seen full width long enough.
  """
  lead = max(POCKET_LEAD_MIN_M, speed * POCKET_LEAD_S) if reach_m is None else reach_m
  length = max(POCKET_MIN_LENGTH_M, speed * POCKET_MIN_LENGTH_S)
  horizon = min(POCKET_SEARCH_M, inner_points[0][-1], outer_points[0][-1], edge_points[0][-1])

  def full(x):
    inner_y = _at(inner_points, x)
    width, edge_width = abs(inner_y - _at(outer_points, x)), abs(inner_y - _at(edge_points, x))
    if not (math.isfinite(width) and math.isfinite(edge_width)):
      raise ValueError("non-finite lane geometry")
    return width >= minimum_width_m and edge_width >= width  # the road edge lies beyond the pocket

  if full(WINDOW_START_M):
    return None  # already a lane beside the car: the window check decides
  x = WINDOW_START_M + POCKET_STEP_M
  while x <= lead and not full(x):
    x += POCKET_STEP_M
  if x > lead or x + length > horizon:
    return None  # opens too far ahead (wait for it), or not seen far enough to know it is a lane
  opening, end = x, x + length
  while x <= end:
    if not full(x):
      return None
    x += POCKET_STEP_M
  return opening


def _lane_geometry(model, direction: int):
  """(inner, outer, edge) points and indices for the side, or None when the frame is unusable."""
  inner, outer, edge = ((1, 0, 0) if direction == -1 else (2, 3, 1))
  if (len(model.laneLines) != 4 or len(model.roadEdges) != 2 or len(model.laneLineProbs) != 4 or
      len(model.laneLineStds) != 4 or len(model.roadEdgeStds) != 2):
    return None
  if (not all(math.isfinite(value) and 0 <= value <= 1 for value in model.laneLineProbs) or
      not all(math.isfinite(value) and value >= 0 for value in list(model.laneLineStds) + list(model.roadEdgeStds))):
    return None
  points = _points(model.laneLines[inner]), _points(model.laneLines[outer]), _points(model.roadEdges[edge])
  if any(p is None for p in points):
    return None
  return (*points, inner, outer, edge)


def opening_pocket_distance(model, direction: int, minimum_width_m: float) -> float | None:
  """Distance ahead (m) where a turn pocket on the signalled side reaches full width, or None.

  Only for a painted pocket at city speed that is not yet beside the car; see the POCKET_* constants.
  """
  try:
    if direction not in (-1, 1) or not math.isfinite(minimum_width_m):
      return None
    geometry = _lane_geometry(model, direction)
    speed = _speed(model)
    if geometry is None or speed is None or speed > POCKET_MAX_SPEED:
      return None
    inner_points, outer_points, edge_points, inner, outer, _ = geometry
    if model.laneLineProbs[inner] < POCKET_MIN_LINE_PROB or model.laneLineProbs[outer] < POCKET_MIN_LINE_PROB:
      return None
    return _opening_pocket(inner_points, outer_points, edge_points, speed, max(minimum_width_m, MIN_LANE_CHANGE_WIDTH_M),
                           reach_m=POCKET_DETECT_M)
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


def adjacent_lane_available(model, direction: int, minimum_width_m: float) -> bool:
  return adjacent_lane_evidence(model, direction, minimum_width_m) is LaneEvidence.AVAILABLE


def adjacent_lane_evidence(model, direction: int, minimum_width_m: float) -> LaneEvidence:
  """Compare the median adjacent width just ahead with the saved minimum."""
  try:
    if not math.isfinite(minimum_width_m) or not 0 <= minimum_width_m <= 4.572 or direction not in (-1, 1):
      return LaneEvidence.UNAVAILABLE
    inner, outer, edge = ((1, 0, 0) if direction == -1 else (2, 3, 1))
    if (len(model.laneLines) != 4 or len(model.roadEdges) != 2 or len(model.laneLineProbs) != 4 or
        len(model.laneLineStds) != 4 or len(model.roadEdgeStds) != 2):
      return LaneEvidence.UNAVAILABLE
    if (not all(math.isfinite(value) and 0 <= value <= 1 for value in model.laneLineProbs) or
        not all(math.isfinite(value) and value >= 0 for value in list(model.laneLineStds) + list(model.roadEdgeStds))):
      return LaneEvidence.UNAVAILABLE
    inner_points = _points(model.laneLines[inner])
    outer_points = _points(model.laneLines[outer])
    edge_points = _points(model.roadEdges[edge])
    if inner_points is None or outer_points is None or edge_points is None:
      return LaneEvidence.UNAVAILABLE
    speed = _speed(model)
    window = min(_window_m(speed), inner_points[0][-1])
    if window <= WINDOW_START_M:
      return LaneEvidence.UNAVAILABLE
    # Evenly spaced in distance, so the median means "over most of the road the change will use".
    step = (window - WINDOW_START_M) / (WINDOW_SAMPLES - 1)
    near = [(x, _at(inner_points, x)) for x in (WINDOW_START_M + i * step for i in range(WINDOW_SAMPLES))]
    lane_distances = [abs(y - _at(outer_points, x)) for x, y in near]
    edge_distances = [abs(y - _at(edge_points, x)) for x, y in near]
    if not all(math.isfinite(value) for value in lane_distances + edge_distances):
      return LaneEvidence.UNAVAILABLE
    width = median(lane_distances)
    edge_width = median(edge_distances)
    faint_outer = model.laneLineProbs[outer] < FAINT_LINE_PROB
    curb_lane = (faint_outer and speed is not None and speed <= CURB_LANE_MAX_SPEED and
                 model.laneLineProbs[inner] >= CURB_LANE_MIN_INNER_PROB and
                 model.roadEdgeStds[edge] <= CURB_LANE_MAX_EDGE_STD and
                 CURB_LANE_MIN_WIDTH_M <= edge_width <= CURB_LANE_MAX_WIDTH_M)
    if curb_lane:
      # Unpainted outer side: the lane runs from the dividing line to the curb.
      width = edge_width
    elif edge_width < width:
      width = 0.0
    # A barely-seen outer line next to the road edge is usually a shoulder, not a lane.
    elif faint_outer and edge_width < width + FAINT_LINE_EDGE_MARGIN_M:
      width = 0.0
    if width >= minimum_width_m:
      return LaneEvidence.AVAILABLE
    if (speed is not None and speed <= POCKET_MAX_SPEED and
        model.laneLineProbs[inner] >= POCKET_MIN_LINE_PROB and model.laneLineProbs[outer] >= POCKET_MIN_LINE_PROB and
        _opening_pocket(inner_points, outer_points, edge_points, speed,
                        max(minimum_width_m, MIN_LANE_CHANGE_WIDTH_M)) is not None):
      return LaneEvidence.AVAILABLE
    return LaneEvidence.WIDTH_DIP if width > 0 else LaneEvidence.UNAVAILABLE
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return LaneEvidence.UNAVAILABLE


class LaneAvailabilityDebouncer:
  """Slow to report a lane, quick to withdraw it.

  Faded lines make the raw signal flicker frame to frame. A lane becomes available only after
  `confirm_frames` consecutive raw sightings for the same signal direction; any miss, direction
  change or blinker-off withdraws it at once.

  `pending` is true only while a fresh signal's first sightings are all positive but not yet
  confirmed, so the driver is not shown "No Lane" for the confirmation window on a clear lane.
  """

  def __init__(self, confirm_frames: int = LANE_AVAILABLE_CONFIRM_FRAMES):
    self.confirm_frames = max(1, int(confirm_frames))
    self.reset()

  def reset(self, direction: int = 0) -> None:
    self.direction = direction
    self.count = 0
    self.missed = False

  @property
  def available(self) -> bool:
    return self.direction != 0 and self.count >= self.confirm_frames

  @property
  def pending(self) -> bool:
    return self.direction != 0 and not self.missed and not self.available

  def update(self, raw_available: bool, direction: int) -> bool:
    if direction not in (-1, 1):
      direction = 0
    if direction != self.direction:
      self.reset(direction)
    if self.direction == 0:
      return False
    if bool(raw_available):
      self.count = min(self.count + 1, self.confirm_frames)
    else:
      self.count = 0
      self.missed = True
    return self.available
