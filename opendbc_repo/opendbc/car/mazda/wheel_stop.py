"""Where the wheel will stop behind the steer-to-zero EPS at parking speed.

From zoompilot (opendbc 04d119f1, 2026-12-07), Copyright (c) 2026-, Zeph Leggett, MIT License.

The EPS takes torque off no faster than EPS_SLEW, so a command that reverses only as the wheel reaches its target
leaves the torque that carries it past (57 and 70 deg in zoompilot's logs). Below ~4.5 m/s the wheel is a damped
spring behind that slew; WheelStopModel gives how far it still turns.
"""
import math
from typing import NamedTuple

from opendbc.car import DT_CTRL
from opendbc.car.mazda.values import CarControllerParams, MazdaFlags


class WheelStopModel(NamedTuple):
  """torque = spring x angle + damping x rate + friction, on the carcontroller's torque scale (actuators.torque)."""
  slew: float                                     # torque per second the EPS takes off
  damping: tuple[list[float], list[float]]        # (m/s, torque per deg/s)
  spring_min: float                               # torque per deg, the floor at a crawl
  speed_fade: tuple[list[float], list[float]]     # (m/s, factor)
  lag: float                                      # s before a new command moves the EPS's output at all

  def travel(self, rate: float, spring: float, damping: float) -> float:
    """Degrees the wheel still turns, signed like rate (deg/s), if the EPS starts taking torque off now at its slew:
    what it covers in the lag, then while the torque comes off. From d(torque)/dt = -slew = spring x rate +
    damping x d(rate)/dt, the rate decays to zero in (damping/spring) ln(1 + spring |rate| / slew) seconds."""
    w = abs(rate)
    if w < 1e-6:
      return 0.0
    x = spring * w / self.slew
    # the series below x = 1e-3, where the closed form loses its digits: damping w^2 / (2 slew)
    travel = damping * w * w / (2. * self.slew) if x < 1e-3 else damping / spring * (w - self.slew / spring * math.log1p(x))
    return math.copysign(travel + w * self.lag, rate)


def get_wheel_stop_model(CP) -> WheelStopModel | None:
  """The model for a Mazda running the steer-to-zero EPS's model steering (MazdaFlags.STEER_TO_ZERO_EPS), else None."""
  if CP.brand != 'mazda' or not (int(CP.flags) & int(MazdaFlags.STEER_TO_ZERO_EPS)):
    return None
  P = CarControllerParams(CP)
  steer_max = float(P.STEER_MAX)  # delivered counts per unit torque
  bp, damping = P.WHEEL_STOP_DAMPING_LOOKUP
  fade_bp, fade = P.WHEEL_STOP_SPEED_FADE
  return WheelStopModel(slew=float(P.EPS_SLEW) / DT_CTRL / steer_max,
                        damping=([float(x) for x in bp], [float(x) / steer_max for x in damping]),
                        spring_min=float(P.WHEEL_STOP_SPRING_MIN) / steer_max,
                        speed_fade=([float(x) for x in fade_bp], [float(x) for x in fade]),
                        lag=float(P.WHEEL_STOP_LAG))
