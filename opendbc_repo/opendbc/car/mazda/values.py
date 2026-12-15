from dataclasses import dataclass, field
from enum import IntFlag
from functools import cache

from opendbc.car import Bus, CarSpecs, DbcDict, DT_CTRL, PlatformConfig, Platforms
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries
from opendbc.car.mazda.eps_model import PLATEAU_REQUEST, SLEW_COUNTS_PER_S, ceiling_lookup, flat_span, small_signal_gain

Ecu = CarParams.Ecu


# Steer torque limits

class CarControllerParams:
  # The EPS-model steering, ported from zoompilot (2026-12-06, docs/zoompilot/mazda-lateral.md). The controller
  # commands delivered torque through the EPS firmware model (eps_model.py): actuators.torque x STEER_MAX is the
  # LKAS_EFFECTIVE it wants, and the carcontroller inverts the EPS's map into the 0x243 request. Every gen1 EPS is
  # the same hardware; legacy firmware only adds the 45 kph floor.
  STEER_MAX = 1200                # delivered counts per unit torque: the scale every tune is on
  # The request envelope, mazda.h's MAZDA_EPS_HW_STEERING_LIMITS; the panda safety tests read these.
  EPS_STEER_MAX = PLATEAU_REQUEST # the map's plateau below 40 km/h; theoretical max_steer 2047
  STEER_DELTA_UP = 10             # request increase per refresh
  STEER_DELTA_DOWN = 10           # equal to the panda's max_rate_down, so driver-limit winddown frames pass
  # Between the map's knee and its plateau a request count moves the delivered torque a fifth to a quarter as far,
  # so a step there counts 2/7: 35 a frame inside it, the same ~9 delivered counts a frame as 10 below the knee.
  # request_deltas() and mazda.h's mazda_flat_span() are the two copies of this rule.
  STEER_DELTA_FLAT_NUM = 5        # counts added to a step ...
  STEER_DELTA_FLAT_DEN = 7        # ... per this many of its counts in that zone
  STEER_RT_DELTA = 320            # the panda's 250 ms allowance, widened by the same rule
  STEER_DRIVER_ALLOWANCE = 15     # allowed driver torque before start limiting
  STEER_DRIVER_MULTIPLIER = 15    # weight driver torque, tuned for the 2022 EPS
  STEER_DRIVER_FACTOR = 1         # from dbc
  STEER_STEP = 1  # 100 Hz
  # The EPS's own slew on delivered torque, per refresh: the command never leads what it applies.
  EPS_SLEW = SLEW_COUNTS_PER_S * DT_CTRL
  # The share of the command kept against an opposing driver torque (counts), the same at every speed. The EPS
  # drops LKAS for 3 s once its filtered driver torque passes 30 counts here against its own LKAS torque for 1.5 s;
  # all of it is given up first.
  STEER_OVERRIDE_BP = [STEER_DRIVER_ALLOWANCE, 27]
  STEER_OVERRIDE_V = [1., 0.]
  # params.toml's tunes, NNFF models and the manual torque override are on upstream's 800 request counts. 800
  # requested is 800 x gain delivered, the map's gain from 50 km/h (0.94) where single-number tunes are fitted:
  # latAccelFactor x TUNE_SCALE, friction and NN torque / TUNE_SCALE.
  TUNE_STEER_MAX = 800
  TUNE_SCALE = STEER_MAX / (TUNE_STEER_MAX * small_signal_gain(100.))
  # torqued learns only from windows whose |STEER_TORQUE_SENSOR|, smoothed over ~0.2 s, never exceeds this. Hands resting on
  # the wheel read 8-15 counts, under steeringPressed's 15, and a resting hand's steady push was being learned as
  # the car's own latAccelOffset (one drive learned -0.12 m/s2 from a right hand). steeringPressed is unchanged.
  LEARNER_DRIVER_TORQUE_MAX = 5
  # A scale on the torque controller's kp: at a crawl this wheel sticks until ~450 counts and then slips, and the
  # EPS's slew takes 0.5-1 s to back off, so upstream's gain limit-cycles. Below 2 m/s it gives gain back.
  LOW_SPEED_KP_SCALE_LOOKUP = ([2., 3., 7.5], [0.6, 0.4, 1.])  # m/s, factor
  # The wheel-stop prediction's plant (wheel_stop.py, zoompilot 2026-12-07), fitted on a CX-5 2022 behind KSD5-3210X-C:
  # the slew is the firmware's (EPS_SLEW), the spring each car's own tune.
  WHEEL_STOP_DAMPING_LOOKUP = ([0.75, 1.6], [4.5, 2.5])  # m/s, delivered counts per deg/s of wheel rate
  WHEEL_STOP_LAG = 0.1                                   # s: the firmware answers a reversal in 12-40 ms; the rest is the loop
  WHEEL_STOP_SPRING_MIN = 3.5                            # delivered counts per deg: tyre scrub, what is left at a crawl
  WHEEL_STOP_SPEED_FADE = ([3., 4.5], [1., 0.])          # m/s, factor: above it the tune does as well on its own
  # The delivered ceiling by speed (m/s, counts): 1117 to 30 km/h, 995 at 40, 622 from 50. controlsd sees saturation.
  EPS_CEILING_LOOKUP = ceiling_lookup()
  # The steer-to-zero EPS engaged but refusing torque (LKAS_BLOCK without TRACK_STATE) this long at road speed, with
  # torque asked for during it, is a lost steering stream: steerFaultTemporary.
  STEER_REFUSED_ALERT_T = 1.0
  STEER_REFUSED_ALERT_MIN_SPEED = 12. * CV.MPH_TO_MS

  @classmethod
  def request_delta(cls, last: int, new: int) -> int:
    """The step the panda allows from one request to the next: mazda_tx_hook's rate."""
    return (cls.STEER_DELTA_UP * cls.STEER_DELTA_FLAT_DEN + cls.STEER_DELTA_FLAT_NUM * flat_span(last, new)) // cls.STEER_DELTA_FLAT_DEN

  @classmethod
  @cache  # every frame; `last` is bounded by EPS_STEER_MAX
  def request_deltas(cls, last: int) -> tuple[int, int]:
    """(up, down): the largest steps from `last` away from zero and toward it that the panda allows. Every smaller
    step in the same direction is allowed too: a step's allowance grows by at most 5/7 of a count per count."""
    def largest(sign: int) -> int:
      step = cls.STEER_DELTA_UP
      while cls.request_delta(last, last + sign * (step + 1)) >= step + 1:
        step += 1
      return step
    away = 1 if last >= 0 else -1
    return largest(away), largest(-away)

  def __init__(self, CP):
    # Use a sample window and margin to stay inside panda's fresher driver-torque envelope.
    self.STEER_DRIVER_SAMPLES = 10
    self.STEER_DRIVER_MARGIN = 2


@dataclass
class MazdaCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.mazda]))


@dataclass(frozen=True, kw_only=True)
class MazdaCarSpecs(CarSpecs):
  tireStiffnessFactor: float = 0.7  # not optimized yet


@dataclass(frozen=True, kw_only=True)
class MazdaCX5_2022CarSpecs(CarSpecs):
  tireStiffnessFactor: float = 1.0


class MazdaFlags(IntFlag):
  # Static flags
  # Gen 1 hardware: same CAN messages and same camera
  GEN1 = 1

  # EPS firmware that steers to zero: no speed floor and LKAS_TRACK_STATE standby semantics.
  STEER_TO_ZERO_EPS = 2
  # Every other gen1 Mazda EPS: the same hardware on firmware that keeps the 45 kph floor.
  LEGACY_FW_EPS = 4
  # Everything keyed on the measured hardware rather than on what the firmware permits.
  EPS_HW = STEER_TO_ZERO_EPS | LEGACY_FW_EPS


class MazdaSafetyFlags(IntFlag):
  # Selects the measured EPS envelope in panda safety; the interface sets it on every gen1 EPS.
  EPS_HW = 2


@dataclass
class MazdaPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'mazda_2017'})
  flags: int = MazdaFlags.GEN1


class CAR(Platforms):
  MAZDA_CX5 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2017-21")],
    MazdaCarSpecs(mass=3655 * CV.LB_TO_KG, wheelbase=2.7, steerRatio=18.1),  # steer ratio from the 2022 CX-5: same rack hardware
  )
  MAZDA_CX9 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2016-20")],
    MazdaCarSpecs(mass=4217 * CV.LB_TO_KG, wheelbase=2.93, steerRatio=17.6),
  )
  MAZDA_3 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 3 2017-18")],
    MazdaCarSpecs(mass=2875 * CV.LB_TO_KG, wheelbase=2.7, steerRatio=14.0)
  )
  MAZDA_6 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 6 2017-20")],
    MazdaCarSpecs(mass=3443 * CV.LB_TO_KG, wheelbase=2.83, steerRatio=15.5)
  )
  MAZDA_CX9_2021 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2021-23", video="https://youtu.be/dA3duO4a0O4")],
    MazdaCarSpecs(mass=4409 * CV.LB_TO_KG, wheelbase=2.93, steerRatio=17.6),
  )
  MAZDA_CX5_2022 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2022-25")],
    MazdaCX5_2022CarSpecs(mass=3728 * CV.LB_TO_KG, wheelbase=2.698, steerRatio=18.1),  # learned; factory spec 15.5
  )


class LKAS_LIMITS:
  STEER_THRESHOLD = 15
  DISABLE_SPEED = 45    # kph
  ENABLE_SPEED = 52     # kph


# (latAccelFactor, friction) on params.toml's scale for a platform whose params.toml entry is
# borrowed: the CX-5 2022's own learned values, not the CX-9 2021's.
TORQUE_TUNES = {
  CAR.MAZDA_CX5_2022: (1.222, 0.154),
}

# Keep steer-to-zero firmware synchronized with the CX-5 2022 EPS entries in fingerprints.py.
STEER_TO_ZERO_EPS_FW = {
  b'K0A1-3210X-A-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',  # CX-8 2023 (Japan)
  b'KBST-3210X-A-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',
  b'KSD5-3210X-C-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',
}

# Platforms that ship the steer-to-zero EPS from the factory: what an unread EPS falls back to.
STEER_TO_ZERO_PLATFORMS = frozenset({CAR.MAZDA_CX5_2022})


class Buttons:
  NONE = 0
  SET_PLUS = 1
  SET_MINUS = 2
  RESUME = 3
  CANCEL = 4


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    # TODO: check data to ensure ABS does not skip ISO-TP frames on bus 0
    Request(
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
  ],
)

DBC = CAR.create_dbc_map()
