"""A steer-to-zero EPS read at startup lifts the lockout limits on any Mazda platform; older EPS firmware keeps them."""
import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.fingerprints import FW_VERSIONS
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, LKAS_LIMITS, STEER_TO_ZERO_EPS_FW
from opendbc.car.common.conversions import Conversions as CV

Ecu = structs.CarParams.Ecu
EPS = (Ecu.eps, 0x730, None)
CX5_2022_EPS = b'KSD5-3210X-C-00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
CX5_2017_EPS = FW_VERSIONS[CAR.MAZDA_CX5][EPS][0]
FLOOR = LKAS_LIMITS.DISABLE_SPEED * CV.KPH_TO_MS


def _params(car, eps=None, logging=False):
  car_fw = [] if eps is None else [structs.CarParams.CarFw(ecu=Ecu.eps, address=0x730, fwVersion=eps, brand='mazda', logging=logging)]
  return CarInterface.get_params(car, gen_empty_fingerprint(), car_fw, False, False, False)


def test_older_eps_firmware_is_not_steer_to_zero():
  assert CX5_2017_EPS not in STEER_TO_ZERO_EPS_FW
  assert set(FW_VERSIONS[CAR.MAZDA_CX5_2022][EPS]) <= STEER_TO_ZERO_EPS_FW


@pytest.mark.parametrize('car', list(CAR))
def test_steer_to_zero_eps_lifts_limits_on_any_platform(car):
  cp = _params(car, CX5_2022_EPS)
  assert not cp.dashcamOnly
  assert cp.minSteerSpeed == 0


@pytest.mark.parametrize('car,dashcam', [
  (CAR.MAZDA_CX9, True),
  (CAR.MAZDA_3, True),
  (CAR.MAZDA_3_2014, True),  # e.g. a 2014 Mazda3 with a 2017 CX-5 EPS swapped in
  (CAR.MAZDA_CX9_2021, False),
  (CAR.MAZDA_CX5_2022, False),  # an older EPS in a 2022 body keeps the speed floor
])
def test_older_eps_keeps_the_lockout_limits(car, dashcam):
  cp = _params(car, CX5_2017_EPS)
  assert cp.dashcamOnly == dashcam
  assert cp.minSteerSpeed == pytest.approx(FLOOR)


@pytest.mark.parametrize('car,dashcam,floor', [
  (CAR.MAZDA_CX5_2022, False, 0.),
  (CAR.MAZDA_CX9_2021, False, FLOOR),
  (CAR.MAZDA_CX9, True, FLOOR),
  (CAR.MAZDA_3_2014, True, FLOOR),
])
def test_unread_eps_falls_back_to_the_platform(car, dashcam, floor):
  for cp in (_params(car), _params(car, CX5_2022_EPS, logging=True)):  # logging-only FW is not a read
    assert cp.dashcamOnly == dashcam
    assert cp.minSteerSpeed == pytest.approx(floor)


def test_this_2014_mazda3_fingerprint_lifts_its_limits():
  car_fw = [structs.CarParams.CarFw(ecu=ecu, address=addr, fwVersion=versions[0], brand='mazda')
            for (ecu, addr, _), versions in FW_VERSIONS[CAR.MAZDA_3_2014].items()]
  cp = CarInterface.get_params(CAR.MAZDA_3_2014, gen_empty_fingerprint(), car_fw, False, False, False)
  assert not cp.dashcamOnly and cp.minSteerSpeed == 0
