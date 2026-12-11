"""Opt-in rear seat belt alert for classic-CAN Hyundai/Kia/Genesis cars (RearSeatBeltAlerts, default off).

Advisory only: it shows an alert and never affects driving. The cluster's seat belt indicators in CGW4
have no published value table, so the monitor does not assume one. It learns the value that means
"buckled" from the driver's indicator while the driver's belt switch reads latched, then:

- a rear seat counts as buckled this trip once its indicator has shown that value for REAR_BUCKLED_S;
- if that seat's indicator then shows anything else for REAR_UNBUCKLED_S while in a forward gear,
  it alerts until the belt is buckled again or the car is put in park.

A seat whose indicator never shows the learned value (no sensor, an empty seat, a different encoding)
never alerts. Park clears what the trip has seen, so passengers getting out never alert.
Most rear seats have no occupancy sensor: an empty seat cannot be told apart from an unbuckled one,
which is why only a belt that came undone during the trip is reported.
"""

from dataclasses import replace

from opendbc.car.hyundai.rear_belt_opt_in import eligible
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.vehicle_selection import read_selection

KEY = 'RearSeatBeltAlerts'
EVENT = 'rearBeltUnbuckled'
LABEL = "Rear Seat Belt Alert"
CONFIRMATION = ("Alert when a rear seat belt that was buckled comes undone while driving? Applies after the next "
                "startup. The car's rear belt data is not documented, so the alert learns it from your own belt; "
                "it cannot see an empty seat or a child who was never buckled. Always check the back seat yourself.")
SEAT_NAMES = ("Rear Left", "Rear Center", "Rear Right")

DRIVER_LEARN_S = 2.0      # driver latched with a steady indicator this long: that value means "buckled"
REAR_BUCKLED_S = 1.0      # a rear seat must show "buckled" this long to count as buckled this trip
REAR_UNBUCKLED_S = 2.0    # and then show anything else this long before alerting
MESSAGE_MAX_AGE_NS = 2_000_000_000


def requested(params) -> bool:
  """Off unless the saved choice is exactly On; any read problem keeps it off."""
  try:
    return params is not None and read_saved(params, KEY, 8) == (b'1', True)
  except Exception:
    return False


class RearBeltMonitor:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.buckled_code: int | None = None
    self._driver_code: int | None = None
    self._driver_since_s = 0.0
    self._clear_trip()

  def _clear_trip(self) -> None:
    self.seen_buckled = [False] * len(SEAT_NAMES)
    self._buckled_for = [0.0] * len(SEAT_NAMES)
    self._unbuckled_for = [0.0] * len(SEAT_NAMES)

  def update(self, dt: float, *, available: bool, driver_latched: bool, driver_code: int, rear_codes,
             forward_gear: bool, park: bool) -> tuple[int, ...]:
    """Seats (indices into SEAT_NAMES) to alert for."""
    if park:
      self._clear_trip()
    if not available or len(rear_codes) != len(SEAT_NAMES):
      # Missing data never alerts and never counts toward a seat being buckled or unbuckled.
      self._driver_code = None
      self._buckled_for = [0.0] * len(SEAT_NAMES)
      self._unbuckled_for = [0.0] * len(SEAT_NAMES)
      return ()

    # Learn "buckled" from the driver: latched switch and a steady indicator.
    if driver_latched and driver_code == self._driver_code:
      self._driver_since_s += dt
      if self._driver_since_s >= DRIVER_LEARN_S:
        if self.buckled_code is not None and self.buckled_code != driver_code:
          self._clear_trip()  # the learned meaning changed: start the trip's seats over
        self.buckled_code = driver_code
    else:
      self._driver_code = driver_code if driver_latched else None
      self._driver_since_s = 0.0
    if self.buckled_code is None:
      return ()

    alerts = []
    for seat, code in enumerate(rear_codes):
      if code == self.buckled_code:
        self._buckled_for[seat] += dt
        self._unbuckled_for[seat] = 0.0
        if self._buckled_for[seat] >= REAR_BUCKLED_S:
          self.seen_buckled[seat] = True
        continue
      self._buckled_for[seat] = 0.0
      if not self.seen_buckled[seat]:
        continue
      self._unbuckled_for[seat] += dt
      if forward_gear and self._unbuckled_for[seat] >= REAR_UNBUCKLED_S:
        alerts.append(seat)
    return tuple(alerts)


def seat_text(seats) -> str:
  return ", ".join(SEAT_NAMES[seat] for seat in seats)


def capability(owner):
  cp = owner.vehicle_params()
  selection = read_selection(owner.params)
  return (str(cp.carFingerprint), str(cp.brand), selection.raw) if eligible(cp) and selection.readable and selection.valid else None


def apply(owner, request):
  if not request.confirmation or request.value not in ('Off', 'On') or request.dependencies:
    return False

  def authorized():
    return bool(
      owner.authority('parked_preferences')
      and request.capability is not None
      and request.capability == capability(owner)
      and request.vehicle_fingerprint == owner.vehicle_fingerprint()
      and request.expected in (None, b'0', b'1')
    )

  return commit_exact(
    owner.params,
    key=KEY,
    max_bytes=8,
    expected=request.expected,
    raw=b'1' if request.value == 'On' else b'0',
    authorized=authorized,
    temp_prefix='.rear-belt-alerts-',
  ).verified


def rows(owner, parked):
  identity = capability(owner)
  if identity is None:
    return ()
  row = owner._bool_row(KEY, LABEL, parked and owner.authority("parked_preferences"),
                        "Alerts when a rear seat belt that was buckled comes undone while driving. Learns the car's "
                        "belt data from your own belt. Cannot see an empty seat or a child who was never buckled. "
                        "Applies after the next startup.")
  return (replace(row, available=row.available and owner._readable(KEY), capability=identity),)
