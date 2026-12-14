from collections import deque
from types import SimpleNamespace

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, rate_limit, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import eps_model, mazdacan
from opendbc.car.mazda.values import CarControllerParams

VisualAlert = structs.CarControl.HUDControl.VisualAlert


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.driver_torque_samples: deque[float] = deque(maxlen=self.params.STEER_DRIVER_SAMPLES)
    # apply_driver_steer_torque_limits' view of the params, with this frame's request steps
    self.request_limits = SimpleNamespace(STEER_DELTA_UP=self.params.STEER_DELTA_UP, STEER_DELTA_DOWN=self.params.STEER_DELTA_DOWN,
                                          STEER_DRIVER_ALLOWANCE=self.params.STEER_DRIVER_ALLOWANCE,
                                          STEER_DRIVER_FACTOR=self.params.STEER_DRIVER_FACTOR,
                                          STEER_DRIVER_MULTIPLIER=self.params.STEER_DRIVER_MULTIPLIER,
                                          STEER_MAX=self.params.EPS_STEER_MAX)
    # The torque the last request commands, settled: the slew's reference. Faded only while the request is making
    # up the fade-in, so a block's fade-out never shrinks the command itself.
    self.command_last = 0.
    self.fade = eps_model.FadeEstimate(DT_CTRL)

  def _eps_model_torque(self, CC, CS, boosting: bool, fade: float, speed_kph: float) -> int:
    """The EPS-model steering (zoompilot, 2026-12-06): the delivered torque wanted, inside the EPS's ceiling and at
    its slew, inverted through the EPS's map into the 0x243 request, then the panda's request-space limits."""
    P = self.params
    ceiling = eps_model.ceiling(speed_kph)
    delivered = float(np.clip(CC.actuators.torque * P.STEER_MAX, -ceiling, ceiling))

    # Give up a share of the command to a driver pushing against it
    driver_opposing = -np.sign(delivered) * CS.out.steeringTorque
    delivered *= float(np.interp(driver_opposing, P.STEER_OVERRIDE_BP, P.STEER_OVERRIDE_V))
    delivered = rate_limit(delivered, self.command_last, -P.EPS_SLEW, P.EPS_SLEW)

    # Through the fade-in after each re-arm the EPS scales its output down; the request makes that up, but never past
    # the map's knee: above it the request moves 3.6 counts per delivered count and 10 a frame could not come back
    # down as the fade rises, overshooting.
    if boosting:
      top = max(eps_model.linear_limit(speed_kph), abs(delivered))
      delivered = float(np.clip(delivered / fade, -top, top))
    new_torque = int(round(eps_model.request_for(delivered, speed_kph)))

    # The worst recent driver-torque sample plus a margin keeps inside the panda's fresher driver-torque envelope
    if new_torque >= 0:
      driver_torque = min(self.driver_torque_samples) - P.STEER_DRIVER_MARGIN
    else:
      driver_torque = max(self.driver_torque_samples) + P.STEER_DRIVER_MARGIN

    # The request's step: wider where it crosses the map's flat zone, as the panda allows
    self.request_limits.STEER_DELTA_UP, self.request_limits.STEER_DELTA_DOWN = P.request_deltas(self.apply_torque_last)
    return apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, driver_torque, self.request_limits)

  def update(self, CC, CS, now_nanos, starpilot_toggles):
    can_sends = []

    self.driver_torque_samples.append(CS.out.steeringTorque)
    if CS.lkas_rejected:
      # The panda reports every 0x243 it refused back on the can stream (src 192). A rejection
      # zeroes its rate-limit reference, so a controller that keeps ramping is refused on every
      # later frame and the EPS loses its stream. Only a command within one step of zero is
      # accepted next, so the ramp restarts there.
      self.apply_torque_last = 0

    apply_torque = 0
    speed_kph = CS.eps_speed * CV.MS_TO_KPH
    fade = self.fade.update(not CS.lkas_blocked)
    boosting = CC.latActive and not CS.lkas_blocked and 0. < fade < 1.
    if CC.latActive:
      apply_torque = self._eps_model_torque(CC, CS, boosting, fade, speed_kph)
    # Exactly zero until the steer-to-zero EPS first applies torque: its start-up check faults on anything else
    if CS.steer_startup_hold:
      apply_torque = 0

    # No CRZ_BTNS is ever sent, neither CANCEL nor RES. Every injected frame takes the counter of
    # the driver's next real frame from the wheel, and injected CANCELs were causing cruise faults.
    # Need to determine the root cause before we can start injecting the cruise cancel command.

    self.apply_torque_last = apply_torque

    # send HUD alerts
    if self.frame % 50 == 0:
      ldw = CC.hudControl.visualAlert == VisualAlert.ldw
      lkas_blocked = CS.lkas_blocked
      steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
      # TODO: find a way to silence audible warnings so we can add more hud alerts
      steer_required = steer_required and CS.lkas_allowed_speed
      can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required, lkas_blocked))

    # send steering command
    can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                      self.frame, apply_torque, CS.cam_lkas))

    new_actuators = CC.actuators.as_builder()
    # What the EPS applies for this request, settled, with its fade
    settled = eps_model.steady_delivered(apply_torque, speed_kph)
    self.command_last = settled * fade if boosting else settled
    new_actuators.torque = settled * fade / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1
    return new_actuators, can_sends
