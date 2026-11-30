"""Mazda display-only gear readout: DBC decode and the starpilotCarState fields."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.dbc import DBC
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, DBC as DBC_MAP
from openpilot.cereal import messaging
from openpilot.starpilot.car.mazda.dashboard import compose, write_gear

# mazda_2014 names the engaged-gear field after the KCD; mazda_2017 calls the same bits MORE_GEAR.
GEAR_FIELD = {'mazda_2017': 'MORE_GEAR', 'mazda_2014': 'GEAR_CURRENT'}


def _decode(dbc: str, frame: bytes) -> tuple[int, int, int | None]:
  sigs = DBC(dbc).name_to_msg['GEAR'].sigs
  manual = sigs['MANUAL_MODE'].get_raw_value(frame) if 'MANUAL_MODE' in sigs else None
  return sigs['GEAR'].get_raw_value(frame), sigs[GEAR_FIELD[dbc]].get_raw_value(frame), manual


@pytest.mark.parametrize('dbc', GEAR_FIELD)
@pytest.mark.parametrize('frame,expected', [
  ('642800000c000000', (4, 6, 0)),  # D, 6th
  ('548900000a000000', (4, 5, 1)),  # manual, 5th: GEAR stays D
  ('122000001c000000', (2, 1, 0)),  # R reports first gear
  ('0120000000000000', (1, 0, 0)),  # P
])
def test_gear_frames_from_a_2014_mazda3(dbc, frame, expected):
  # Manual mode is only confirmed on the 2014 Mazda3; mazda_2017 stays as upstream and never reports it.
  assert _decode(dbc, bytes.fromhex(frame)) == (expected if dbc == 'mazda_2014' else (*expected[:2], None))


def test_mazda_3_2014_uses_its_own_dbc():
  assert DBC_MAP[CAR.MAZDA_3_2014][Bus.pt] == 'mazda_2014'
  assert DBC_MAP[CAR.MAZDA_3][Bus.pt] == 'mazda_2017'


def _message():
  return messaging.new_message('starpilotCarState')


@pytest.mark.parametrize('number,manual,valid,expected', [
  (4, False, True, (4, False)),
  (6, True, True, (6, True)),
  (0, False, True, (0, False)),
  (15, True, True, (0, True)),  # out of range gear: unknown number, mode still shown
  (4, True, False, (0, False)),  # invalid CAN publishes unknown
])
def test_write_gear(number, manual, valid, expected):
  message = write_gear(NS(gear_number=number, manual_mode=manual), NS(canValid=valid, canTimeout=False), _message())
  assert (message.starpilotCarState.gearNumber, message.starpilotCarState.manualMode) == expected


@pytest.mark.parametrize('car', (CAR.MAZDA_3, CAR.MAZDA_3_2014))
def test_compose_publishes_gear_for_gen1_mazda(car):
  cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  parsed = NS(gear_number=3, manual_mode=True, dashboard_stop_sign=None)
  message = compose(cp, parsed, NS(canValid=True, canTimeout=False), None, car_state_stamp=1)
  assert (message.starpilotCarState.gearNumber, message.starpilotCarState.manualMode) == (3, True)
