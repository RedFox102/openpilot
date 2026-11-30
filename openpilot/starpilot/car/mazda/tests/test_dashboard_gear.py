"""Mazda display-only gear readout: DBC decode and the starpilotCarState fields."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.dbc import DBC
from opendbc.car import gen_empty_fingerprint
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.cereal import messaging
from openpilot.starpilot.car.mazda.dashboard import compose, write_gear


def _decode(frame: bytes) -> dict[str, int]:
  message = DBC('mazda_2017').name_to_msg['GEAR']
  return {name: signal.get_raw_value(frame) for name, signal in message.sigs.items() if name in ('GEAR', 'MORE_GEAR', 'MANUAL_MODE')}


@pytest.mark.parametrize('frame,expected', [
  ('642800000c000000', {'GEAR': 4, 'MORE_GEAR': 6, 'MANUAL_MODE': 0}),  # D, 6th
  ('548900000a000000', {'GEAR': 4, 'MORE_GEAR': 5, 'MANUAL_MODE': 1}),  # manual, 5th: GEAR stays D
  ('122000001c000000', {'GEAR': 2, 'MORE_GEAR': 1, 'MANUAL_MODE': 0}),  # R reports first gear
  ('0120000000000000', {'GEAR': 1, 'MORE_GEAR': 0, 'MANUAL_MODE': 0}),  # P
])
def test_gear_frames_from_a_2014_mazda3(frame, expected):
  assert _decode(bytes.fromhex(frame)) == expected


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


def test_compose_publishes_gear_for_gen1_mazda():
  cp = CarInterface.get_params(CAR.MAZDA_3, gen_empty_fingerprint(), [], False, False, False)
  parsed = NS(gear_number=3, manual_mode=True, dashboard_stop_sign=None)
  message = compose(cp, parsed, NS(canValid=True, canTimeout=False), None, car_state_stamp=1)
  assert (message.starpilotCarState.gearNumber, message.starpilotCarState.manualMode) == (3, True)
