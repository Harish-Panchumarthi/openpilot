"""Optional Hyundai CAN-FD camera stop-sign and EV drive-mode observations, and classic-CAN
factory parking sensors; never a longitudinal control grant."""
import time

from openpilot.cereal import messaging

from opendbc.car.hyundai.values import HyundaiFlags
from openpilot.starpilot.car.mazda.dashboard import write_stop_sign

DRIVE_MODE_MAX_AGE_NS = 2_000_000_000
# PAS11 is event-driven while the parking system is active; older data is not shown.
PARKING_MAX_AGE_NS = 1_000_000_000
PARKING_ZONES = 6
# CGW4 is periodic; an older observation means the car stopped sending it.
REAR_BELT_MAX_AGE_NS = 2_000_000_000
REAR_SEATS = 3
# CGW1 is sent at 10 Hz.
WIPER_MAX_AGE_NS = 1_000_000_000
# TPMS11 arrives about 5 times a second.
TIRE_MAX_AGE_NS = 2_000_000_000
TIRES = 4
DRIVE_MODE_ECO = 4
DRIVE_MODE_SPORT = 5


def capable(cp):
  return cp.brand == 'hyundai' and bool(int(cp.flags) & HyundaiFlags.CANFD) and not cp.notCar


def compose(cp, parsed, state, message, *, car_state_stamp):
  if not capable(cp):
    if cp.brand == 'hyundai' and not cp.notCar and getattr(parsed, 'parking_sensors', None) is not None:
      message = write_parking_sensors(parsed, state, message, car_state_stamp=car_state_stamp)
    if cp.brand == 'hyundai' and not cp.notCar and getattr(parsed, 'rear_belts', None) is not None:
      message = write_rear_belts(parsed, state, message, car_state_stamp=car_state_stamp)
    if cp.brand == 'hyundai' and not cp.notCar and getattr(parsed, 'wipers', None) is not None:
      message = write_wipers(parsed, state, message, car_state_stamp=car_state_stamp)
    if cp.brand == 'hyundai' and not cp.notCar and getattr(parsed, 'tires', None) is not None:
      message = write_tires(parsed, state, message, car_state_stamp=car_state_stamp)
    return message
  message = write_stop_sign(parsed, state, message, car_state_stamp=car_state_stamp)
  return write_drive_mode(parsed, state, message)


def write_parking_sensors(parsed, state, message, *, car_state_stamp):
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  observation = getattr(parsed, 'parking_sensors', None)
  fresh = False
  if (type(observation) is tuple and len(observation) == 2 and len(observation[0]) == PARKING_ZONES and
      type(observation[1]) is int and state.canValid and not state.canTimeout):
    age = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)) - observation[1]
    fresh = 0 <= age <= PARKING_MAX_AGE_NS
  message.starpilotCarState.parkingSensorsAvailable = fresh
  message.starpilotCarState.parkingSensorLevels = list(observation[0]) if fresh else [0] * PARKING_ZONES
  return message


def write_rear_belts(parsed, state, message, *, car_state_stamp):
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  observation = getattr(getattr(parsed, 'rear_belts', None), 'observation', None)
  fresh = False
  if (type(observation) is tuple and len(observation) == 3 and type(observation[1]) is tuple and
      len(observation[1]) == REAR_SEATS and type(observation[2]) is int and state.canValid and not state.canTimeout):
    age = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)) - observation[2]
    fresh = 0 <= age <= REAR_BELT_MAX_AGE_NS
  message.starpilotCarState.rearBeltsAvailable = fresh
  message.starpilotCarState.driverBeltIndicator = observation[0] if fresh else 0
  message.starpilotCarState.rearBeltIndicators = list(observation[1]) if fresh else [0] * REAR_SEATS
  return message


def write_wipers(parsed, state, message, *, car_state_stamp):
  """Front wipers running (rain), for the wet-road following gap; false when the reading is stale."""
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  observation = getattr(parsed, 'wipers', None)
  fresh = False
  if (type(observation) is tuple and len(observation) == 2 and type(observation[0]) is bool and
      type(observation[1]) is int and state.canValid and not state.canTimeout):
    age = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)) - observation[1]
    fresh = 0 <= age <= WIPER_MAX_AGE_NS
  message.starpilotCarState.wipersRunning = bool(fresh and observation[0])
  return message


def write_tires(parsed, state, message, *, car_state_stamp):
  """Tire pressures as the cluster shows them, for the StarPilot app only (never on the driving screen)."""
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  observation = getattr(parsed, 'tires', None)
  fresh = False
  if (type(observation) is tuple and len(observation) == 2 and type(observation[1]) is int and
      type(observation[0]) is tuple and len(observation[0]) == 4 and len(observation[0][0]) == TIRES and
      len(observation[0][3]) == TIRES and state.canValid and not state.canTimeout):
    age = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)) - observation[1]
    fresh = 0 <= age <= TIRE_MAX_AGE_NS
  pressures, unit, warning, low = observation[0] if fresh else ((0,) * TIRES, 0, False, (False,) * TIRES)
  message.starpilotCarState.tiresAvailable = fresh
  message.starpilotCarState.tirePressures = [max(0, min(255, int(value))) for value in pressures]
  message.starpilotCarState.tirePressureUnit = max(0, min(255, int(unit)))
  message.starpilotCarState.tireWarning = bool(warning)
  message.starpilotCarState.tiresLow = [bool(value) for value in low]
  return message


def write_drive_mode(parsed, state, message):
  observation = getattr(parsed, 'drive_mode', None)
  if type(observation) is not tuple or len(observation) != 2 or not state.canValid or state.canTimeout:
    return message
  mode, stamp = observation
  age = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)) - stamp
  if 0 <= age <= DRIVE_MODE_MAX_AGE_NS:
    message.starpilotCarState.ecoGear = mode == DRIVE_MODE_ECO
    message.starpilotCarState.sportGear = mode == DRIVE_MODE_SPORT
  return message
