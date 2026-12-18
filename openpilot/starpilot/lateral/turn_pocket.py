"""Turn-pocket mode: with the turn signal on and a turn pocket opening on that side, move into it first.

Approaching an intersection the turn signal otherwise means "turn here": below 20 mph it asks the model to
turn at once (navigation/intent.py signal_desire), and up to 31 mph a predicted turn cancels a pending lane
change (signal_turn.py). Neither moves the car into the left-turn bay or right-turn lane that opens before
the intersection, so the car stays in the through lane.

While a painted pocket is seen opening ahead on the signalled side (adjacent_lane_evidence.opening_pocket_distance),
this holds the turn request off and lets the ordinary lane change run, down to POCKET_MIN_SPEED_MPS. The lane
change still waits until the pocket is about to reach full width (adjacent_lane_available), and still needs
the signal, a clear blind spot and the driver's nudge or automatic lane changes. Once the car is in the pocket
the mode ends and the turn is handled as before. A new signal is needed for another pocket.
"""

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

POCKET_MIN_SPEED_MPS = 10 * CV.MPH_TO_MS
CONFIRM_FRAMES = 3  # ~0.15 s of consecutive sightings before the mode starts
LOST_S = 1.0  # pocket out of sight this long before the change starts: back to normal turn handling
MAX_HOLD_S = 20.0  # never hold a turn off longer than this for one pocket


class TurnPocketEntry:
  def __init__(self):
    self.reset()

  def reset(self, direction: int = 0) -> None:
    self.direction = direction
    self.seen = 0
    self.active = False
    self.started = False
    self.done = False  # this signal already used (or gave up) its pocket
    self.lost_s = 0.0
    self.held_s = 0.0

  def update(self, direction: int, pocket_seen: bool, lane_ready: bool, lane_change_state) -> bool:
    """direction: -1 left / 1 right / 0 no single signal. Returns whether turn-pocket mode is on.

    Only an opening pocket (`pocket_seen`) starts the mode; an ordinary adjacent lane never does, so a
    turn at an intersection is not held off for an oncoming lane. Once started, the pocket having become
    a full lane beside the car (`lane_ready`) also keeps it going until the lane change begins.
    """
    if direction not in (-1, 1):
      direction = 0
    if direction != self.direction:
      self.reset(direction)
    if self.direction == 0 or self.done:
      return False

    if not self.active:
      self.seen = self.seen + 1 if pocket_seen else 0
      if self.seen >= CONFIRM_FRAMES:
        self.active = True
        self.lost_s = self.held_s = 0.0
      return self.active

    self.held_s += DT_MDL
    changing = lane_change_state in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)
    if changing:
      self.started = True
    elif self.started:
      self._finish()  # in the pocket: the turn is handled as usual from here
      return False
    if not self.started:
      self.lost_s = 0.0 if pocket_seen or lane_ready else self.lost_s + DT_MDL
      if self.lost_s > LOST_S:
        self._finish()
        return False
    if self.held_s > MAX_HOLD_S and not changing:
      self._finish()
      return False
    return True

  def _finish(self) -> None:
    self.active = False
    self.done = True
