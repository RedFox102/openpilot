"""Optional Mazda camera observation; never a longitudinal control grant."""
import time

from opendbc.car.mazda.values import CAR, MazdaFlags
from openpilot.cereal import messaging

MAX_AGE_NS = 150_000_000
DASHBOARD_CARS = frozenset(CAR)


def capable(cp):
  # Read-only observation scope is separate from active-control/AOL admission.
  # Dom's intentional dashboard commit explicitly covers all six GEN1 IDs.
  return (cp.brand == 'mazda' and cp.carFingerprint in DASHBOARD_CARS and int(cp.flags) == int(MazdaFlags.GEN1) and not cp.notCar)


def compose(cp, parsed, state, message, *, car_state_stamp):
  if not capable(cp):
    return message
  message = write_stop_sign(parsed, state, message, car_state_stamp=car_state_stamp)
  message = write_gear(parsed, state, message)
  return write_ieloop(parsed, state, message, car_state_stamp=car_state_stamp)


# 0x4DB arrives at 10 Hz (gaps up to ~110 ms); 0x20A at ~67 Hz.
IELOOP_MAX_AGE_NS = 300_000_000


def _fresh(observed_boot_ns: int, car_state_stamp: int, max_age_ns: int) -> bool:
  """Whether a boot-clock CAN stamp is recent relative to this monotonic carState stamp."""
  before = time.monotonic_ns()
  boot = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))
  after = time.monotonic_ns()
  if not 0 <= after - before <= 1_000_000:
    return False
  age = boot - observed_boot_ns
  return 0 <= age <= max_age_ns and 0 < before - age <= car_state_stamp


def write_ieloop(parsed, state, message, *, car_state_stamp):
  """Display-only i-ELOOP capacitor readout; a car without one, or stale data, publishes unavailable."""
  sp = message.starpilotCarState
  sp.ieloopAvailable, sp.ieloopChargePercent, sp.ieloopChargeLevel, sp.ieloopRegen, sp.ieloopRegenLevel = False, 0, 0, False, 0
  reading = getattr(parsed, 'ieloop', None)
  if (reading is None or not state.canValid or state.canTimeout or type(reading.stamp_ns) is not int or
      not _fresh(reading.stamp_ns, car_state_stamp, IELOOP_MAX_AGE_NS)):
    return message
  if not (0 <= reading.charge_percent <= 100 and 0 <= reading.charge_level <= 6 and 0 <= reading.regen_level <= 15):
    return message
  sp.ieloopAvailable = True
  sp.ieloopChargePercent, sp.ieloopChargeLevel = reading.charge_percent, reading.charge_level
  sp.ieloopRegen, sp.ieloopRegenLevel = bool(reading.regen), reading.regen_level
  return message


def write_gear(parsed, state, message):
  """Display-only gear readout; invalid or out-of-range data publishes "unknown" (0, not manual)."""
  number = getattr(parsed, 'gear_number', 0)
  valid = bool(state.canValid and not state.canTimeout)
  message.starpilotCarState.gearNumber = number if valid and type(number) is int and 1 <= number <= 6 else 0
  message.starpilotCarState.manualMode = valid and bool(getattr(parsed, 'manual_mode', False))
  return message


def write_stop_sign(parsed, state, message, *, car_state_stamp):
  if message is None:
    message = messaging.new_message('starpilotCarState', valid=bool(state.canValid), logMonoTime=car_state_stamp)
    message.starpilotCarState.sourceCarStateMonoTime = car_state_stamp
  # Missing or stale optional camera data must not invalidate unrelated evidence.
  message.starpilotCarState.dashboardStopSign = 0
  before = time.monotonic_ns()
  boot = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))
  after = time.monotonic_ns()
  observation = getattr(parsed, 'dashboard_stop_sign', None)
  if (type(observation) is tuple and len(observation) == 2 and type(observation[0]) is bool and
      type(observation[1]) is int and 0 <= after - before <= 1_000_000 and state.canValid and not state.canTimeout):
    age = boot - observation[1]
    stamp = before - age
    if 0 <= age <= MAX_AGE_NS and 0 < stamp <= car_state_stamp:
      message.starpilotCarState.dashboardStopSign = int(observation[0])
  return message
