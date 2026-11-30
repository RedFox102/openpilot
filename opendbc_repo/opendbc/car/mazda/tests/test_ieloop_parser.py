"""i-ELOOP display data rides in an unmonitored parser on mazda_2014 cars only."""
from opendbc.can import CANParser
from opendbc.car import gen_empty_fingerprint
from opendbc.car.mazda.carstate import CarState, IeloopParser, IELOOP_MESSAGES
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from opendbc.car import Bus

# Frames from a 2014 Mazda3 regen event
REGEN_CONTROL_REGEN = bytes.fromhex('4990e48c00014880')  # regenerating, 70 %
REGEN_CONTROL_IDLE = bytes.fromhex('49a0e24e00000880')  # not regenerating, 39 %
DISPLAY_REGEN = bytes.fromhex('a400000000000000')  # charge bar 4, regen level 10
DISPLAY_IDLE = bytes.fromhex('0100000800000000')  # charge bar 1, no regen


def _parsers(car):
  return CarState.get_can_parsers(CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False))


def test_only_mazda_2014_reads_ieloop():
  assert isinstance(_parsers(CAR.MAZDA_3_2014)[Bus.pt], IeloopParser)
  for car in CAR:
    if car != CAR.MAZDA_3_2014:
      parser = _parsers(car)[Bus.pt]
      assert type(parser) is CANParser


def test_reading_from_real_frames():
  parser = _parsers(CAR.MAZDA_3_2014)[Bus.pt]
  assert parser.reading() is None  # nothing received yet
  parser.update([(1_000_000_000, [(0x20A, REGEN_CONTROL_REGEN, 0), (0x4DB, DISPLAY_REGEN, 0)])])
  reading = parser.reading()
  assert (reading.charge_percent, reading.charge_level, reading.regen, reading.regen_level) == (70, 4, True, 10)
  assert reading.stamp_ns == 1_000_000_000
  parser.update([(1_050_000_000, [(0x20A, REGEN_CONTROL_IDLE, 0)])])
  reading = parser.reading()
  assert (reading.charge_percent, reading.regen) == (39, False)
  assert reading.stamp_ns == 1_000_000_000  # the older of the two sources
  parser.update([(1_100_000_000, [(0x4DB, DISPLAY_IDLE, 0)])])
  assert parser.reading().charge_level == 1


def test_ieloop_never_affects_powertrain_validity():
  parser = _parsers(CAR.MAZDA_3_2014)[Bus.pt]
  parser.update([(1_000_000_000, [(0x20A, REGEN_CONTROL_REGEN, 0), (0x4DB, DISPLAY_REGEN, 0)])])
  assert not set(IELOOP_MESSAGES) & set(parser.message_states)  # not monitored by the powertrain parser
  assert all(state.ignore_alive for state in parser.ieloop_parser.message_states.values())
  # Frames on another bus, or of the wrong length, are not i-ELOOP data
  fresh = _parsers(CAR.MAZDA_3_2014)[Bus.pt]
  fresh.update([(1_000_000_000, [(0x20A, REGEN_CONTROL_REGEN, 2), (0x4DB, DISPLAY_REGEN[:4], 0)])])
  assert fresh.reading() is None
