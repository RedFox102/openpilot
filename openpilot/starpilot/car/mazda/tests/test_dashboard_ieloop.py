"""Mazda i-ELOOP readout on starpilotCarState: fresh, valid, in-range data only."""
import time
from types import SimpleNamespace as NS

import pytest

from opendbc.car.mazda.carstate import IeloopReading
from openpilot.cereal import messaging
from openpilot.starpilot.car.mazda.dashboard import IELOOP_MAX_AGE_NS, write_ieloop

VALID = NS(canValid=True, canTimeout=False)


def _boot_now():
  return time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))


def _write(reading, state=VALID):
  message = messaging.new_message('starpilotCarState')
  write_ieloop(NS(ieloop=reading), state, message, car_state_stamp=time.monotonic_ns() + 1_000_000)
  sp = message.starpilotCarState
  return sp.ieloopAvailable, sp.ieloopChargePercent, sp.ieloopChargeLevel, sp.ieloopRegen, sp.ieloopRegenLevel


def test_fresh_reading_is_published():
  assert _write(IeloopReading(70, 4, True, 10, _boot_now())) == (True, 70, 4, True, 10)
  assert _write(IeloopReading(39, 1, False, 0, _boot_now())) == (True, 39, 1, False, 0)


@pytest.mark.parametrize('reading,state', [
  (None, VALID),  # a car without i-ELOOP
  (IeloopReading(70, 4, True, 10, 0), VALID),  # never received
  (IeloopReading(70, 4, True, 10, -1), VALID),
  (IeloopReading(101, 4, True, 10, None), VALID),
  (IeloopReading(70, 7, True, 10, None), VALID),  # out of range
  (IeloopReading(70, 4, True, 10, None), NS(canValid=False, canTimeout=False)),
  (IeloopReading(70, 4, True, 10, None), NS(canValid=True, canTimeout=True)),
])
def test_unavailable(reading, state):
  if reading is not None and reading.stamp_ns is None:
    reading = reading._replace(stamp_ns=_boot_now())
  assert _write(reading, state) == (False, 0, 0, False, 0)


def test_stale_reading_is_unavailable():
  assert _write(IeloopReading(70, 4, True, 10, _boot_now() - IELOOP_MAX_AGE_NS - 50_000_000)) == (False, 0, 0, False, 0)
