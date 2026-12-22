"""Opt-in cluster speed limit for classic-CAN cars whose LKAS12/Navi_HU layouts are not verified.

Verified cars (CLASSIC_DASHBOARD_CARS) read the cluster limit from the main parsers. On other
classic-CAN cars the layout may differ, so the owner opts in per car and every reading passes a
plausibility filter before it reaches the dashboard limit tracker. Like the optional camera lead
decoders, the opt-in sources live in isolated parsers outside CarInterface.can_parsers, so they can
never affect canValid or canTimeout.
"""

import math

from opendbc.can import CANParser
from opendbc.can.dbc import DBC as CANDBC
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.dashboard_speed_limit import Status, parser_expiry

# Same sources, order and buses as the verified path in carstate.
SOURCES = (("cam", "LKAS12", "CF_Lkas_TsrSpeed_Display_Clu"), ("pt", "Navi_HU", "SpeedLim_Nav_Clu"))
BUS_NUMBERS = {"pt": 0, "cam": 2}

STABLE_NS = 1_000_000_000     # a value must be held this long before it is reported
JUMP_HOLD_NS = 3_000_000_000  # a change of more than one step must be held this long
MPH_RANGE, MPH_STEP = (10, 85), 5
KPH_RANGE, KPH_STEP = (20, 130), 10


def _hyundai_values():
  from opendbc.car.hyundai.values import CLASSIC_DASHBOARD_CARS, DBC, HyundaiFlags, is_blended
  return CLASSIC_DASHBOARD_CARS, DBC, HyundaiFlags, is_blended


def available_sources(cp) -> tuple[tuple[str, str, str], ...]:
  """Sources whose message and signal the car's DBC defines."""
  _, dbc_map, _, _ = _hyundai_values()
  try:
    known = CANDBC(dbc_map[cp.carFingerprint][Bus.pt]).name_to_msg
  except (KeyError, FileNotFoundError, RuntimeError, ValueError):
    return ()
  return tuple(source for source in SOURCES if source[1] in known and source[2] in known[source[1]].sigs)


def eligible(cp) -> bool:
  """Classic-CAN Hyundai/Kia/Genesis that is not already verified and whose DBC defines a source."""
  verified, dbc_map, flags, is_blended = _hyundai_values()
  return bool(cp is not None and cp.brand == "hyundai" and not cp.notCar and
              not int(cp.flags) & flags.CANFD and not is_blended(cp) and
              cp.carFingerprint in dbc_map and cp.carFingerprint not in verified and
              available_sources(cp))


def standard_limit(raw, is_metric: bool) -> bool:
  """A posted limit a sign can actually show: 10-85 mph in fives, or 20-130 km/h in tens."""
  (low, high), step = (KPH_RANGE, KPH_STEP) if is_metric else (MPH_RANGE, MPH_STEP)
  return type(raw) is int and low <= raw <= high and raw % step == 0


class PlausibilityFilter:
  """Turn raw cluster readings into accepted limits, or None (unknown).

  A reading is accepted only when it is a standard posted limit that has been held unchanged for
  STABLE_NS. A change of more than one step from the last accepted limit must be held for
  JUMP_HOLD_NS instead. Anything else, including the time a new value is still being held, is unknown.
  """

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.accepted: int | None = None
    self.candidate: int | None = None
    self.candidate_since_ns = 0
    self.is_metric: bool | None = None

  def update(self, sample_ns: int, raw: int | None, is_metric: bool) -> int | None:
    if is_metric != self.is_metric:
      self.reset()
      self.is_metric = is_metric
    if raw is None or not standard_limit(raw, is_metric):
      self.candidate = None
      return None
    if raw != self.candidate:
      self.candidate, self.candidate_since_ns = raw, sample_ns
    step = KPH_STEP if is_metric else MPH_STEP
    jump = self.accepted is not None and abs(raw - self.accepted) > step
    if sample_ns - self.candidate_since_ns < (JUMP_HOLD_NS if jump else STABLE_NS):
      return None
    self.accepted = raw
    return raw


def select_raw(readings, sample_ns: int) -> tuple[int | None, int]:
  """First fresh reading in the cluster's 1-252 limit range, best source first, as in hyundai_can_best_sign."""
  for raw, valid_until_ns in readings:
    if valid_until_ns > sample_ns and 1 <= raw <= 252:
      return raw, valid_until_ns
  return None, 0


class UnverifiedDashboardLimit:
  """Isolated opt-in limit sources plus the plausibility filter in front of the tracker."""

  def __init__(self, dbc_name: str, sources):
    self.sources = tuple(sources)
    self.parsers: dict[str, CANParser] = {}
    for bus, bus_number in BUS_NUMBERS.items():
      messages = sorted({message for source_bus, message, _ in self.sources if source_bus == bus})
      if messages:
        # NaN: subscribe without a frequency gate; these parsers are never part of canValid anyway.
        self.parsers[bus] = CANParser(dbc_name, [(message, math.nan) for message in messages], bus_number)
    self.filter = PlausibilityFilter()

  def update(self, can_packets) -> None:
    for parser in self.parsers.values():
      parser.update(can_packets)

  def observe(self, tracker, is_metric: bool) -> None:
    readings, latest_ns = [], 0
    for bus, message, signal in self.sources:
      parser = self.parsers.get(bus)
      if parser is None:
        continue
      timestamp, expiry = parser_expiry(parser, message, signal)
      if timestamp > 0:
        readings.append((int(parser.vl[message][signal]), expiry))
        latest_ns = max(latest_ns, timestamp)
    if latest_ns <= tracker.observation.observed_ns:
      return
    raw, expiry = select_raw(readings, latest_ns)
    accepted = self.filter.update(latest_ns, raw, is_metric)
    if accepted is None:
      tracker.update(latest_ns, Status.UNKNOWN)
    else:
      tracker.update(latest_ns, Status.VALID, accepted * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS),
                     valid_until_ns=expiry)


def install(ci, requested: bool) -> bool:
  """Attach the opt-in sources to a created CarInterface. Returns whether they are active."""
  cp = ci.CP
  if not requested or not eligible(cp) or getattr(ci.CS, "unverified_dashboard_limit", None) is not None:
    return False
  _, dbc_map, _, _ = _hyundai_values()
  ci.CS.unverified_dashboard_limit = UnverifiedDashboardLimit(dbc_map[cp.carFingerprint][Bus.pt], available_sources(cp))
  return True
