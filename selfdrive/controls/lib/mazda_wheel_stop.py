"""Stop the wheel on target at parking speed behind the steer-to-zero Mazda EPS.

From zoompilot (latcontrol_torque_ext_zp.py, bdf440bbe, 2026-12-08), Copyright (c) 2026-, Zeph Leggett, MIT License.

Below 4.5 m/s the proportional term also acts on the angle the wheel will stop at (opendbc's WheelStopModel), in
place of the tune's derivative: the EPS slews torque off no faster than it builds it, so a command that reverses only
as the wheel arrives leaves the torque that carries it past. The integrator keeps the measured error.
"""
import math

import numpy as np

from opendbc.car.mazda.wheel_stop import WheelStopModel, get_wheel_stop_model
from openpilot.common.filter_simple import FirstOrderFilter

# The request arrives in 20 Hz steps: its rate is read through this, s.
TARGET_RATE_TAU = 0.1


def pid_output_with_d(pid, d: float) -> float:
  """The PIDController's output with its derivative term replaced: its own sum and clip, re-run."""
  pid.d = d
  pid.control = min(max(pid.p + pid.i + pid.d + pid.f, pid.neg_limit), pid.pos_limit)
  return pid.control


class WheelStop:
  def __init__(self, model: WheelStopModel, dt: float):
    self.model = model
    self.dt = dt
    self._target_prev = 0.0
    self._target_rate = FirstOrderFilter(0.0, TARGET_RATE_TAU, dt)
    self._commanded_prev = False

  @classmethod
  def for_car(cls, CP, dt: float) -> 'WheelStop | None':
    model = get_wheel_stop_model(CP)
    return None if model is None else cls(model, dt)

  def idle(self) -> None:
    """A frame that did not steer: the request's rate starts over on the next one."""
    self._commanded_prev = False

  def _update_target_rate(self, desired_curvature: float) -> float:
    if not self._commanded_prev:
      self._target_prev = desired_curvature
      self._target_rate.x = 0.0
    self._commanded_prev = True
    rate = (desired_curvature - self._target_prev) / self.dt
    self._target_prev = desired_curvature
    return self._target_rate.update(rate)

  def apply(self, lac, CS, VM, desired_curvature: float, output_lataccel: float, kp: float | None = None) -> float:
    """The PID's lateral-acceleration output, re-summed with the predicted-travel term; unchanged above the model's
    speed range or with the driver turning the wheel. Call on every steering frame (idle() on the others). kp: the
    proportional gain the error actually sees (pid.k_p when None)."""
    model = self.model
    # read on every commanded frame, so the first one in range, or after the driver lets go, has it
    target_rate = self._update_target_rate(desired_curvature)
    v_ego = CS.vEgo
    if v_ego >= model.speed_fade[0][-1] or CS.steeringPressed:
      return output_lataccel
    curvature_per_deg = VM.calc_curvature(math.radians(1.0), v_ego, 0.0)
    if curvature_per_deg == 0.0:
      return output_lataccel
    deg_to_lat_accel = curvature_per_deg * v_ego ** 2
    # torque per degree of wheel: what the tune holds a degree's lateral acceleration with, never under the tyres' scrub
    spring = max(model.spring_min, abs(lac.torque_from_lateral_accel(deg_to_lat_accel, lac.torque_params)))
    damping = float(np.interp(v_ego, model.damping[0], model.damping[1]))
    # On the rate the wheel closes on its target: desired curvature is the controller's sign, the wheel's reversed
    travel = model.travel(CS.steeringRateDeg + target_rate / abs(curvature_per_deg), spring, damping)
    weight = float(np.interp(v_ego, model.speed_fade[0], model.speed_fade[1]))
    pid = lac.pid
    # measurement = -curvature(angle) v^2, so the travel moves it by -curvature(travel) v^2
    lead = (pid.k_p if kp is None else kp) * travel * deg_to_lat_accel
    return pid_output_with_d(pid, (1.0 - weight) * pid.d + weight * lead)
