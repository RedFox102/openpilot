#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.mazda.values import CarControllerParams, MazdaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety


class TestMazdaSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0]]
  STANDSTILL_THRESHOLD = .1
  RELAY_MALFUNCTION_ADDRS = {0: (0x243, 0x440)}
  FWD_BLACKLISTED_ADDRS = {2: [0x243, 0x440]}

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 25
  MAX_TORQUE_LOOKUP = [0], [800]

  MAX_RT_DELTA = 300

  DRIVER_TORQUE_ALLOWANCE = 15
  DRIVER_TORQUE_FACTOR = 1

  # Mazda actually does not set any bit when requesting torque
  NO_STEER_REQ_BIT = True

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, 0)
    self.safety.init_tests()

  def _torque_meas_msg(self, torque):
    values = {"STEER_TORQUE_MOTOR": torque}
    return self.packer.make_can_msg_safety("STEER_TORQUE", 0, values)

  def _torque_driver_msg(self, torque):
    values = {"STEER_TORQUE_SENSOR": torque}
    return self.packer.make_can_msg_safety("STEER_TORQUE", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_REQUEST": torque}
    return self.packer.make_can_msg_safety("CAM_LKAS", 0, values)

  def _speed_msg(self, speed):
    values = {"SPEED": speed}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_ON": brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def _user_gas_msg(self, gas):
    values = {"PEDAL_GAS": gas}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRZ_ACTIVE": enable}
    return self.packer.make_can_msg_safety("CRZ_CTRL", 0, values)

  def _button_msg(self, resume=False, cancel=False):
    values = {
      "CAN_OFF": cancel,
      "CAN_OFF_INV": (cancel + 1) % 2,
      "RES": resume,
      "RES_INV": (resume + 1) % 2,
    }
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, values)

  def test_buttons(self):
    # only cancel allows while controls not allowed
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertFalse(self._tx(self._button_msg(resume=True)))

    # do not block resume if we are engaged already
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertTrue(self._tx(self._button_msg(resume=True)))

  def _toggle_aol(self, toggle_on):
    # CRZ_CTRL, CRZ_AVAILABLE is the main on button
    values = {"CRZ_AVAILABLE": 1 if toggle_on else 0}
    return self.packer.make_can_msg_panda("CRZ_CTRL", 0, values)


class TestMazdaEpsHwSafety(TestMazdaSafety):
  """The measured EPS envelope the interface sets on every Mazda (zoompilot, 2026-12-06): the 1320-count request
  envelope with the EPS's own 10/10 slew, widened inside the EPS map's flat zone. The numbers are the controller's, so
  the panda is proven against exactly what the car side runs: a panda max_rate_down above the controller's retreat
  rate refuses every frame of a driver-override winddown."""
  MAX_RATE_UP = CarControllerParams.STEER_DELTA_UP
  MAX_RATE_DOWN = CarControllerParams.STEER_DELTA_DOWN
  MAX_TORQUE_LOOKUP = [0], [CarControllerParams.EPS_STEER_MAX]
  MAX_RT_DELTA = CarControllerParams.STEER_RT_DELTA

  DRIVER_TORQUE_ALLOWANCE = CarControllerParams.STEER_DRIVER_ALLOWANCE
  DRIVER_TORQUE_FACTOR = CarControllerParams.STEER_DRIVER_MULTIPLIER

  def _accepts(self, last, new, rt_last=None):
    self.safety.set_desired_torque_last(last)
    self.safety.set_rt_torque_last(last if rt_last is None else rt_last)
    return self._tx(self._torque_cmd_msg(new))

  def test_against_torque_driver(self):
    # max_torque is the flat zone's top, where the least retreat under the driver is 32, not 10
    P, top = CarControllerParams, CarControllerParams.EPS_STEER_MAX
    self.MAX_RATE_DOWN = next(s for s in range(1, top) if s >= P.request_delta(top, top - s))
    super().test_against_torque_driver()

  def test_flat_zone_rate(self):
    # 10 a frame outside the zone between the map's knee (660) and plateau (1320), 35 inside it, on both sides of
    # zero: the most the request may climb, and the least it must retreat while the driver pushes against it
    self.safety.set_controls_allowed(True)
    for sign in (1, -1):
      self._reset_torque_driver_measurement(0)
      for last, step in ((0, 10), (300, 10), (649, 10), (650, 10), (660, 35), (900, 35), (1285, 35), (655, 22)):
        with self.subTest(sign=sign, last=last, step=step):
          self.assertTrue(self._accepts(sign * last, sign * (last + step)))
          self.assertFalse(self._accepts(sign * last, sign * (last + step + 1)))
      top = CarControllerParams.EPS_STEER_MAX
      self.assertFalse(self._accepts(sign * top, sign * (top + 1)))
      self._reset_torque_driver_measurement(-sign * 127)
      # the least retreat is the smallest step that covers its own allowance: 32 inside the zone
      for last, step, least in ((300, 10, 10), (660, 10, 10), (670, 17, 17), (1000, 35, 32), (1320, 35, 32)):
        with self.subTest(sign=sign, last=last, down=step):
          self.assertTrue(self._accepts(sign * last, sign * (last - step)))
          self.assertTrue(self._accepts(sign * last, sign * (last - step - 1)))
          self.assertTrue(self._accepts(sign * last, sign * (last - least)))
          self.assertFalse(self._accepts(sign * last, sign * (last - least + 1)))

  def test_flat_zone_rate_is_the_controllers(self):
    # every request the controller may hold. Hands off: its largest step away from zero is accepted and one more is
    # not. Driver against it: its retreat is accepted, one less is not.
    self.safety.set_controls_allowed(True)
    P = CarControllerParams
    for sign in (1, -1):
      for mag in range(P.EPS_STEER_MAX + 1):
        last = sign * mag
        up, down = P.request_deltas(last)
        self._reset_torque_driver_measurement(0)
        if mag + up <= P.EPS_STEER_MAX:
          self.assertTrue(self._accepts(last, sign * (mag + up)), (last, up))
          self.assertFalse(self._accepts(last, sign * (mag + up + 1)), (last, up))
        if mag > down and not mag % 7:
          self._reset_torque_driver_measurement(-sign * 127)
          for step in range(1, down + 3):
            new = sign * (mag - step)
            self.assertEqual(step >= P.request_delta(last, new), self._accepts(last, new), (last, new))

  def test_flat_zone_realtime_limit(self):
    # 320 in 250 ms outside the zone; a count inside it weighs 2/7
    self.safety.set_controls_allowed(True)
    self._reset_torque_driver_measurement(0)
    for sign in (1, -1):
      for rt_last, most in ((0, 320), (300, 620), (500, 1220), (520, 1290)):
        with self.subTest(sign=sign, rt_last=rt_last):
          self.assertTrue(self._accepts(sign * (most - 5), sign * most, sign * rt_last))
          self.assertFalse(self._accepts(sign * (most - 4), sign * (most + 1), sign * rt_last))

  def test_flat_zone_ramp_fits_the_realtime_limit(self):
    # the fastest ramp the rate allows, zero to the top, with the timer advancing 10 ms a frame
    self._reset_torque_driver_measurement(0)
    for sign in (1, -1):
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self._set_prev_torque(0)
      torque, frames = 0, 0
      while abs(torque) < CarControllerParams.EPS_STEER_MAX:
        torque = sign * min(abs(torque) + CarControllerParams.request_deltas(torque)[0], CarControllerParams.EPS_STEER_MAX)
        frames += 1
        self.safety.set_timer(frames * 10000)
        self.assertTrue(self._tx(self._torque_cmd_msg(torque)), (frames, torque))
      self.assertEqual(frames, 66 + 19)

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, MazdaSafetyFlags.EPS_HW)
    self.safety.init_tests()


if __name__ == "__main__":
  unittest.main()
