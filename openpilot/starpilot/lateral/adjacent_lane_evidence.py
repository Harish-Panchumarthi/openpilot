"""Same-frame adjacent width for automatic lane changes."""

import bisect
import math
from statistics import median

from openpilot.selfdrive.modeld.constants import ModelConstants

# Below this the model is not really seeing the outer line; its position is a guess.
FAINT_LINE_PROB = 0.2
FAINT_LINE_EDGE_MARGIN_M = 1.0  # road the edge must leave beyond a faint outer line
# Narrowest lane any lane change (automatic or driver-nudged) may start into.
MIN_LANE_CHANGE_WIDTH_M = 2.5
# Consecutive model frames (~0.3 s at 20 Hz) a lane must be seen before it counts as available.
LANE_AVAILABLE_CONFIRM_FRAMES = 6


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


def adjacent_lane_available(model, direction: int, minimum_width_m: float) -> bool:
  """Compare median adjacent width with the saved minimum."""
  try:
    if not math.isfinite(minimum_width_m) or not 0 <= minimum_width_m <= 4.572 or direction not in (-1, 1):
      return False
    inner, outer, edge = ((1, 0, 0) if direction == -1 else (2, 3, 1))
    if (len(model.laneLines) != 4 or len(model.roadEdges) != 2 or len(model.laneLineProbs) != 4 or
        len(model.laneLineStds) != 4 or len(model.roadEdgeStds) != 2):
      return False
    if (not all(math.isfinite(value) and 0 <= value <= 1 for value in model.laneLineProbs) or
        not all(math.isfinite(value) and value >= 0 for value in list(model.laneLineStds) + list(model.roadEdgeStds))):
      return False
    inner_points = _points(model.laneLines[inner])
    outer_points = _points(model.laneLines[outer])
    edge_points = _points(model.roadEdges[edge])
    if inner_points is None or outer_points is None or edge_points is None:
      return False
    xs, ys = inner_points
    lane_distances = [abs(y - _at(outer_points, x)) for x, y in zip(xs, ys, strict=True)]
    edge_distances = [abs(y - _at(edge_points, x)) for x, y in zip(xs, ys, strict=True)]
    if not all(math.isfinite(value) for value in lane_distances + edge_distances):
      return False
    width = median(lane_distances)
    edge_width = median(edge_distances)
    if edge_width < width:
      width = 0.0
    # A barely-seen outer line next to the road edge is usually a shoulder, not a lane.
    elif model.laneLineProbs[outer] < FAINT_LINE_PROB and edge_width < width + FAINT_LINE_EDGE_MARGIN_M:
      width = 0.0
    return width >= minimum_width_m
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False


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
