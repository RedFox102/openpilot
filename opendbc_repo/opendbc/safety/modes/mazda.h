#pragma once

#include "opendbc/safety/declarations.h"

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

// The measured gen1 EPS envelope (values.py CarControllerParams; ported from zoompilot); the interface sets it on
// every Mazda.
#define MAZDA_PARAM_EPS_HW 2U

static bool mazda_eps_hw = false;

// The EPS maps the request to torque through a table with two bends (eps_model.py): past 660 counts a request
// count moves the delivered torque a fifth to a quarter as far, up to 1320. How many of the counts between two
// requests lie in that zone, on either side of zero. CarControllerParams.request_delta is the car side's copy.
#define MAZDA_EPS_KNEE 660
#define MAZDA_EPS_PLATEAU 1320
static int mazda_min_int(int a, int b) {
  return (a < b) ? a : b;
}
static int mazda_max_int(int a, int b) {
  return (a > b) ? a : b;
}
static int mazda_flat_span(int a, int b) {
  int lo = mazda_min_int(a, b);
  int hi = mazda_max_int(a, b);
  int pos = mazda_min_int(hi, MAZDA_EPS_PLATEAU) - mazda_max_int(lo, MAZDA_EPS_KNEE);
  int neg = mazda_min_int(hi, -MAZDA_EPS_KNEE) - mazda_max_int(lo, -MAZDA_EPS_PLATEAU);
  return mazda_max_int(pos, 0) + mazda_max_int(neg, 0);
}

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if ((int)msg->bus == MAZDA_MAIN) {
    if (msg->addr == MAZDA_ENGINE_DATA) {
      // sample speed: scale by 0.01 to get kph
      int speed = (msg->data[2] << 8) | msg->data[3];
      vehicle_moving = speed > 10; // moving when speed > 0.1 kph
    }

    if (msg->addr == MAZDA_STEER_TORQUE) {
      int torque_driver_new = msg->data[0] - 127U;
      // update array of samples
      update_sample(&torque_driver, torque_driver_new);
    }

    // enter controls on rising edge of ACC, exit controls on ACC off
    if (msg->addr == MAZDA_CRZ_CTRL) {
      bool cruise_engaged = msg->data[0] & 0x8U;
      pcm_cruise_check(cruise_engaged);

      acc_main_on = GET_BIT(msg, 17U);
    }

    if (msg->addr == MAZDA_ENGINE_DATA) {
      gas_pressed = (msg->data[4] || (msg->data[5] & 0xF0U));
    }

    if (msg->addr == MAZDA_PEDALS) {
      brake_pressed = (msg->data[0] & 0x10U);
    }
  }
}

static bool mazda_tx_hook(const CANPacket_t *msg) {
  // Upstream's envelope, the no-param default.
  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // The measured EPS envelope. max_torque is where the EPS's map stops giving more torque (its plateau below
  // 40 km/h). The rate is about the EPS's 933 counts/s slew at 100 Hz, with max_rate_down equal to the controller's
  // retreat rate so driver-limit winddown frames stay valid. A count inside the map's flat zone weighs 2/7 of one
  // outside it, in both rates and in the real-time delta: 35 a frame there delivers what 10 a frame does below the
  // knee.
  int eps_hw_torque = 0;
  if ((msg->bus == (unsigned char)MAZDA_MAIN) && (msg->addr == MAZDA_LKAS)) {
    eps_hw_torque = (((msg->data[0] & 0x0FU) << 8) | msg->data[1]) - 2048U;
  }
  const int eps_hw_rate = (70 + (5 * mazda_flat_span(desired_torque_last, eps_hw_torque))) / 7;
  const TorqueSteeringLimits MAZDA_EPS_HW_STEERING_LIMITS = {
    .max_torque = MAZDA_EPS_PLATEAU,
    .max_rate_up = eps_hw_rate,
    .max_rate_down = eps_hw_rate,
    .max_rt_delta = (2240 + (5 * mazda_flat_span(rt_torque_last, eps_hw_torque))) / 7,
    .driver_torque_multiplier = 15,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  bool tx = true;
  // Check if msg is sent on the main BUS
  if (msg->bus == (unsigned char)MAZDA_MAIN) {
    // steer cmd checks
    if (msg->addr == MAZDA_LKAS) {
      int desired_torque = (((msg->data[0] & 0x0FU) << 8) | msg->data[1]) - 2048U;

      const TorqueSteeringLimits *limits = &MAZDA_STEERING_LIMITS;
      if (mazda_eps_hw) {
        limits = &MAZDA_EPS_HW_STEERING_LIMITS;
      }
      if (steer_torque_cmd_checks(desired_torque, -1, *limits)) {
        tx = false;
      }
    }

    // cruise buttons check
    if (msg->addr == MAZDA_CRZ_BTNS) {
      // allow resume spamming while controls allowed, but
      // only allow cancel while controls not allowed
      bool cancel_cmd = (msg->data[0] == 0x1U);
      if (!controls_allowed && !cancel_cmd) {
        tx = false;
      }
    }
  }

  return tx;
}

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {{MAZDA_LKAS, 0, 8, .check_relay = true}, {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false}, {MAZDA_LKAS_HUD, 0, 8, .check_relay = true}};

  static RxCheck mazda_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  return BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
}

const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
};
