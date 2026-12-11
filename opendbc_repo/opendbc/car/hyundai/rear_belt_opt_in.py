"""Opt-in reader for the rear seat belt indicators on classic-CAN Hyundai/Kia/Genesis cars.

CGW4 carries the cluster's seat belt indicator for the driver and each rear seat. The DBC has no
value table for them, so nothing here interprets the values: openpilot's rear belt monitor learns
which value means "buckled" from the driver indicator while the driver's belt switch reads latched.

Like the other opt-in sources, the parser is isolated: it is never part of CarInterface.can_parsers,
so it can never affect canValid or canTimeout, and it only reads.
"""

import math

from opendbc.can import CANParser
from opendbc.can.dbc import DBC as CANDBC
from opendbc.car import Bus

MESSAGE = "CGW4"
BUS = 0
DRIVER_SIGNAL = "CF_Gway_DrvSeatBeltInd"
# StarPilotCarState.rearBeltIndicators order: rear left, rear center, rear right.
REAR_SIGNALS = ("CF_Gway_RLSeatBeltInd", "CF_Gway_RCSeatBeltInd", "CF_Gway_RRSeatBeltInd")


def _hyundai_values():
  from opendbc.car.hyundai.values import DBC, HyundaiFlags
  return DBC, HyundaiFlags


def eligible(cp) -> bool:
  """Classic-CAN Hyundai/Kia/Genesis whose DBC defines CGW4 with the driver and rear indicators."""
  dbc_map, flags = _hyundai_values()
  try:
    if cp is None or cp.brand != "hyundai" or cp.notCar or int(cp.flags) & flags.CANFD:
      return False
    message = CANDBC(dbc_map[cp.carFingerprint][Bus.pt]).name_to_msg.get(MESSAGE)
  except (AttributeError, KeyError, FileNotFoundError, RuntimeError, TypeError, ValueError):
    return False
  return message is not None and all(signal in message.sigs for signal in (DRIVER_SIGNAL, *REAR_SIGNALS))


class RearBeltReader:
  """Raw indicators: (driver, (rear left, rear center, rear right), CAN boot-time stamp), or None."""

  def __init__(self, dbc_name: str):
    # NaN: subscribe without a frequency gate; this parser is never part of canValid anyway.
    self.parser = CANParser(dbc_name, [(MESSAGE, math.nan)], BUS)
    self.observation = None

  def update(self, can_packets) -> None:
    self.parser.update(can_packets)
    stamp = int(self.parser.ts_nanos[MESSAGE][DRIVER_SIGNAL])
    if stamp <= 0:
      return
    values = self.parser.vl[MESSAGE]
    self.observation = (int(values[DRIVER_SIGNAL]), tuple(int(values[signal]) for signal in REAR_SIGNALS), stamp)


def install(ci, requested: bool) -> bool:
  """Attach the reader to a created CarInterface. Returns whether it is active."""
  cp = ci.CP
  if not requested or not eligible(cp) or getattr(ci.CS, "rear_belts", None) is not None:
    return False
  dbc_map, _ = _hyundai_values()
  ci.CS.rear_belts = RearBeltReader(dbc_map[cp.carFingerprint][Bus.pt])
  return True
