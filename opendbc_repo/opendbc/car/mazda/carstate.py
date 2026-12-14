from cereal import custom
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, DT_CTRL, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mazda.values import DBC, LKAS_LIMITS, CarControllerParams, MazdaFlags

ButtonType = structs.CarState.ButtonEvent.Type
STEER_REFUSED_ALERT_FRAMES = round(CarControllerParams.STEER_REFUSED_ALERT_T / DT_CTRL)


class CarState(CarStateBase):
  def __init__(self, CP, FPCP):
    super().__init__(CP, FPCP)

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["GEAR"]["GEAR"]

    self.crz_btns_counter = 0
    self.acc_active_last = False
    self.lkas_allowed_speed = False
    self.lkas_blocked = False
    self.lkas_effective = 0
    self.lkas_track_state = False
    # The speed the EPS indexes its torque map and limit by
    self.eps_speed = 0.
    self.steer_to_zero = bool(CP.flags & MazdaFlags.STEER_TO_ZERO_EPS)
    # The EPS's LKAS state machine, read from its firmware (zoompilot docs/zoompilot/mazda-lateral.md, "LKAS_BLOCK
    # and the EPS state machine"). Until it first applies torque in this session its start-up check may still be
    # watching for exactly zero requests, and a nonzero one there is a latched LKAS_FAULT.
    self.steer_startup_hold = self.steer_to_zero
    # LKAS_BLOCK with LKAS_TRACK_STATE clear is the EPS engaged but refusing torque (or faulted), not its standby:
    # frames since it began, and whether we have tried to steer since it began.
    self.lkas_refused_frames = 0
    self.lkas_refused_ours = False
    self.steer_refused_alert = False
    # Our 0x243 frames the panda refused since the last cycle, reported back on the can stream
    # with src 192 (bus 0 + 0xC0). Zero-torque refusals while disengaged are not counted.
    self.lkas_rejected = 0
    # Last frame's invalidLkasSetting: with the car's lane keep off the EPS applies nothing by
    # design and its block is no fault.
    self.lkas_setting_invalid = False

    self.distance_button = 0

  def update_lkas_state(self, v_ego_raw: float, lkas_request: float, steer_rate_received: bool) -> None:
    """The steer-to-zero EPS's LKAS state, from its own STEER_RATE report."""
    # The start-up check passes before the EPS can first leave standby, so a zero request until then costs nothing
    # it would have applied. Only a received frame counts: the parser reads LKAS_BLOCK 0 before the first one.
    if steer_rate_received and not self.lkas_blocked:
      self.steer_startup_hold = False

    refused = self.lkas_blocked and not self.lkas_track_state and not self.lkas_setting_invalid
    self.lkas_refused_frames = self.lkas_refused_frames + 1 if refused else 0
    # Ours only if torque was asked for during the refusal: the EPS echoing a nonzero request, or the panda refusing
    # one. Lateral turned off leaves the same block with nothing but zeros behind it.
    self.lkas_refused_ours = refused and (self.lkas_refused_ours or lkas_request != 0 or self.lkas_rejected > 0)
    # Armed at road speed, then held while the refusal lasts
    self.steer_refused_alert = refused and (self.steer_refused_alert or (
      self.lkas_refused_frames >= STEER_REFUSED_ALERT_FRAMES and self.lkas_refused_ours and
      v_ego_raw >= CarControllerParams.STEER_REFUSED_ALERT_MIN_SPEED))

  def update(self, can_parsers, starpilot_toggles) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    prev_distance_button = self.distance_button
    self.distance_button = cp.vl["CRZ_BTNS"]["DISTANCE_LESS"]

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["FL"],
      cp.vl["WHEEL_SPEEDS"]["FR"],
      cp.vl["WHEEL_SPEEDS"]["RL"],
      cp.vl["WHEEL_SPEEDS"]["RR"],
    )

    # Match panda speed reading
    speed_kph = cp.vl["ENGINE_DATA"]["SPEED"]
    # The speed the EPS indexes its torque map and limit by
    self.eps_speed = speed_kph * CV.KPH_TO_MS
    ret.standstill = speed_kph <= .1

    can_gear = int(cp.vl["GEAR"]["GEAR"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    ret.genericToggle = bool(cp.vl["BLINK_INFO"]["HIGH_BEAMS"])
    ret.leftBlindspot = cp.vl["BSM"]["LEFT_BS_STATUS"] != 0
    ret.rightBlindspot = cp.vl["BSM"]["RIGHT_BS_STATUS"] != 0
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(40, cp.vl["BLINK_INFO"]["LEFT_BLINK"] == 1,
                                                                      cp.vl["BLINK_INFO"]["RIGHT_BLINK"] == 1)

    ret.steeringAngleDeg = cp.vl["STEER"]["STEER_ANGLE"]
    ret.steeringTorque = cp.vl["STEER_TORQUE"]["STEER_TORQUE_SENSOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > LKAS_LIMITS.STEER_THRESHOLD

    ret.steeringTorqueEps = cp.vl["STEER_TORQUE"]["STEER_TORQUE_MOTOR"]
    ret.steeringRateDeg = cp.vl["STEER_RATE"]["STEER_ANGLE_RATE"]

    # TODO: this should be from 0 - 1.
    ret.brakePressed = cp.vl["PEDALS"]["BRAKE_ON"] == 1
    ret.brake = cp.vl["BRAKE"]["BRAKE_PRESSURE"]

    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["DRIVER_SEATBELT"] == 0
    ret.doorOpen = any([cp.vl["DOORS"]["FL"], cp.vl["DOORS"]["FR"],
                        cp.vl["DOORS"]["BL"], cp.vl["DOORS"]["BR"]])

    # TODO: this should be from 0 - 1.
    ret.gasPressed = cp.vl["ENGINE_DATA"]["PEDAL_GAS"] > 0

    # Either due to low speed or hands off
    self.lkas_blocked = cp.vl["STEER_RATE"]["LKAS_BLOCK"] == 1

    # LKAS_EFFECTIVE distinguishes partial delivery from a complete block.
    self.lkas_effective = cp.vl["STEER_RATE"]["LKAS_EFFECTIVE"]
    self.lkas_track_state = cp.vl["STEER_RATE"]["LKAS_TRACK_STATE"] == 1
    # Count the torque requests the panda turned away; a refused zero carries nothing.
    self.lkas_rejected = sum(1 for v in can_parsers[Bus.loopback].vl_all["CAM_LKAS"]["LKAS_REQUEST"] if v != 0)
    if self.steer_to_zero:
      self.update_lkas_state(ret.vEgoRaw, cp.vl["STEER_RATE"]["LKAS_REQUEST"], len(cp.vl_all["STEER_RATE"]["LKAS_BLOCK"]) > 0)

    if self.CP.minSteerSpeed > 0:
      # LKAS is enabled at 52kph going up and disabled at 45kph going down
      # wait for LKAS_BLOCK signal to clear when going up since it lags behind the speed sometimes
      if speed_kph > LKAS_LIMITS.ENABLE_SPEED and not self.lkas_blocked:
        self.lkas_allowed_speed = True
      elif speed_kph < LKAS_LIMITS.DISABLE_SPEED:
        self.lkas_allowed_speed = False
    else:
      self.lkas_allowed_speed = True

    # TODO: the signal used for available seems to be the adaptive cruise signal, instead of the main on
    #       it should be used for carState.cruiseState.nonAdaptive instead
    ret.cruiseState.available = cp.vl["CRZ_CTRL"]["CRZ_AVAILABLE"] == 1
    ret.cruiseState.enabled = cp.vl["CRZ_CTRL"]["CRZ_ACTIVE"] == 1
    ret.cruiseState.standstill = cp.vl["PEDALS"]["STANDSTILL"] == 1
    ret.cruiseState.speed = cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] * CV.KPH_TO_MS

    # Stock LKAS must be on: the EPS applies no LKAS torque otherwise. A faulted camera also sends LANE_LINES 0,
    # which is a fault, not the driver switching LKAS off.
    camera_faulted = cp_cam.vl["CAM_LANEINFO"]["ERR_BIT"] == 1 or cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1
    ret.invalidLkasSetting = cp_cam.vl["CAM_LANEINFO"]["LANE_LINES"] == 0 and not camera_faulted
    self.lkas_setting_invalid = ret.invalidLkasSetting

    if ret.cruiseState.enabled:
      if not self.lkas_allowed_speed and self.acc_active_last:
        self.low_speed_alert = True
      else:
        self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # Check if LKAS is disabled due to lack of driver torque when all other states indicate
    # it should be enabled (steer lockout). Don't warn until we actually get lkas active
    # and lose it again, i.e, after initial lkas activation
    if not self.steer_to_zero:
      ret.steerFaultTemporary = self.lkas_allowed_speed and self.lkas_blocked
    else:
      # The EPS's standby (TRACK_STATE) is never a fault: a stop, a driver override or the 3 s re-arm
      ret.steerFaultTemporary = self.steer_refused_alert

    self.acc_active_last = ret.cruiseState.enabled

    self.crz_btns_counter = cp.vl["CRZ_BTNS"]["CTR"]

    # camera signals
    self.cam_lkas = cp_cam.vl["CAM_LKAS"]
    self.cam_laneinfo = cp_cam.vl["CAM_LANEINFO"]
    # The EPS's own fault. The camera latches ERR_BIT_1 about 5 s after it; its error bits are no longer
    # copied into our 0x243 (mazdacan.create_steering_control).
    ret.steerFaultPermanent = cp.vl["STEER_RATE"]["LKAS_FAULT"] == 1

    # TODO: add button types for inc and dec
    ret.buttonEvents = create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise})

    fp_ret = custom.StarPilotCarState.new_message()

    fp_ret.dashboardStopSign = 1 if cp_cam.vl["CAM_TRAFFIC_SIGNS"]["STOP_SIGN"] == 9 else 0

    return ret, fp_ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [("CAM_TRAFFIC_SIGNS", 0)], 2),
      # Our own 0x243 frames the panda refused, reported back with src = bus + 0xC0. Sporadic by
      # nature, so never part of canValid or canTimeout.
      Bus.loopback: CANParser(DBC[CP.carFingerprint][Bus.pt], [("CAM_LKAS", float("nan"))], 192),
    }
