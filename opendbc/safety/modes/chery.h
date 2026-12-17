#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/defaults.h"

// Chery (Jaecoo J7 PHEV, etc.) — TX whitelist for LANE_KEEP; cruise engagement gates controls_allowed
// via HUD on camera bus (matches chery_general_pt.dbc + CarState cruise parsing).
#define CHERY_LANE_KEEP    0x345U
#define CHERY_TIGGO22_LK   0x220U
#define CHERY_STEER_STATUS 0x307U  // STEER_STATUS — Tiggo 2022-24 cam->PT drop + PT spoof
#define CHERY_LKAS_INFO    0x394U
#define CHERY_HUD          0x387U
#define CHERY_LKA_STATUS   0x3A5U  // Tiggo 2022-24 ACC enable (TIGGO_8_ACC_ENABLE)
#define CHERY_TIGGO22_METER 0x305U  // Tiggo 2022-24 cluster SET_SPEED / DISTANCE_BAR
#define CHERY_PCM_BUTTONS  0x360U
#define CHERY_OMODA_SAFETY_PARAM          1U
#define CHERY_OMODA_NO_TORQUE_SPOOF_PARAM 2U
#define CHERY_ICAUR_SAFETY_PARAM          4U
#define CHERY_NATIVE_HUD_FWD_PARAM        8U
#define CHERY_TIGGO22_SAFETY_PARAM       16U  // HUD on bus 1 (2022-24), 0x220 LKAS on bus 2
#define CHERY_JETOUR_SAFETY_PARAM        32U
// PT-side messages that carry driver-torque / steering-input info. We block them
// from forwarding to the camera bus *while controls_allowed* (cruise engaged) and
// feed the camera our own spoofed copies instead, so the hands-on-wheel detector
// sees pinned "driver-on-wheel" torque values.
#define CHERY_EPS            0x1D3U  // DRIVER_TORQUE, STEERING_ANGLE — spoofed on bus 2
#define CHERY_WHEELSPEED_2   0x313U  // 787 — WHEEL_FL / WHEEL_FR for standstill pre-arm
#define CHERY_ICAUR_WHEELSPEED_A 0x222U  // 546 — iCaur FL/FR on PT bus 0

// True when FL/FR wheel speeds are near zero; used to pre-arm PT->cam torque blocks
// while parked (matches CarController cam_spoof at standstill).

// ---------- capa 3 (T1) ----------
#define CHERY_GAS 0xFAU  // T1 SALIDA 06-12: pedal del acelerador
#define CHERY_T1_PT107 0x107U  // T1 SALIDA2 06-12: byte14 0x80 = acelerador pisado (CAN FD 32 bytes)
#define CHERY_T1_PT160 0x160U  // T1 SALIDA2 06-12: byte1 = pedido del conductor
#define CHERY_T1_ACC 0x3A2U  // T1 PASAMANO 07-12: pedido de aceleracion del ACC (camara -> auto)
#define CHERY_T1_ACC_MAX_RAW 1400U  // T1 PASAMANO: +2,0 m/s2 (raw*0,005-5)
#define CHERY_T1_ACC_WIN 60000U  // T1 PASAMANO: 60 ms sin copia del Kommu = vuelve el de la camara
// T1 VOLANTE200 09-12: segunda barrera del volante. Angulos en decimas de grado.
#define CHERY_T1_ANG_CERO 7801  // valor crudo de 0 grados (0,1 * raw - 780,1)
#define CHERY_T1_ANG_PASO 60  // 6 grados por mensaje (el Kommu usa 4)
#define CHERY_T1_ANG_INICIO 250  // al tomar el volante: a 25 grados o menos del angulo real (el Kommu usa 20)

static int chery_t1_angulo(const CANPacket_t *msg) {  // T1 VOLANTE200: mismo formato en 0x1D3 y 0x345
  const uint32_t raw = ((uint32_t)msg->data[0] << 6U) | ((uint32_t)msg->data[1] >> 2U);
  return (int)raw - CHERY_T1_ANG_CERO;
}

// T1 VOLANTE200: true = el pedido de giro activo se puede mandar al auto
static bool chery_t1_volante_ok(int ang) {
  static const AngleSteeringLimits T1_LIMITES = {.max_angle = 3600, .angle_deg_to_can = 10.0f, .frequency = 50U};
  // T1 TOPE360: 360 grados hasta 16 km/h, 250 a 20, 160 a 25, 120 desde 30 km/h. Se resta 1 m/s para no frenar pedidos buenos por diferencia de lectura.
  static const struct lookup_t T1_TOPE = {{4.4444f, 5.5556f, 6.9444f}, {360.0f, 250.0f, 160.0f}};
  static const struct lookup_t T1_TOPE_2 = {{6.9444f, 8.3333f, 8.3333f}, {160.0f, 120.0f, 120.0f}};
  const float vel = ((float)safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0f;
  const float tope_f = (safety_interpolate((vel < 6.9444f) ? T1_TOPE : T1_TOPE_2, vel) * T1_LIMITES.angle_deg_to_can) + 1.0f;
  const int tope = (int)tope_f;

  bool mal = !safety.controls_allowed;
  mal = mal || safety_max_limit_check(ang, tope, -tope);
  if (safety.chery_t1_lk_activo) {
    mal = mal || safety_max_limit_check(ang, safety.desired_angle_last + CHERY_T1_ANG_PASO, safety.desired_angle_last - CHERY_T1_ANG_PASO);
  } else {
    mal = mal || safety_max_limit_check(ang, safety.angle_meas.max + CHERY_T1_ANG_INICIO, safety.angle_meas.min - CHERY_T1_ANG_INICIO);
  }
  // el contador de mensajes por segundo se lleva siempre, como en el original (|=)
  const bool rt_mal = rt_angle_rate_limit_check(T1_LIMITES);
  mal = mal || rt_mal;
  // despues de un rechazo, el proximo pedido tiene que arrancar otra vez cerca del angulo real
  safety.chery_t1_lk_activo = !mal;
  safety.desired_angle_last = ang;
  return !mal;
}

static void chery_rx_hook(const CANPacket_t *msg) {
  // T1 VOLANTE200: angulo real del volante y velocidad, para la segunda barrera
  if (safety_setup.chery_jetour_safety && (msg->bus == 0U)) {
    if (msg->addr == CHERY_EPS) {
      update_sample(&safety.angle_meas, chery_t1_angulo(msg));
    }
    if (msg->addr == CHERY_WHEELSPEED_2) {
      const uint32_t rueda_i = ((uint32_t)msg->data[0] << 8U) | msg->data[1];
      const uint32_t rueda_d = ((uint32_t)msg->data[2] << 8U) | msg->data[3];
      const float ruedas = (float)rueda_i + (float)rueda_d;
      UPDATE_VEHICLE_SPEED(ruedas * 0.5f * 0.01f * KPH_TO_MS);
    }
  }

  // Tiggo 8 Pro 2022-24: match CarState — ACC enable is LKA_STATUS (0x3A5) on PT.
  // TIGGO_8_ACC_ENABLE flickers low at standstill while ACC still holds; latch for
  // pcm_cruise_check so controls_allowed stays aligned with CarState cruise latch.
  if (safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_TIGGO22_METER) &&
      (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    safety.chery_tiggo22_set_speed = msg->data[0];           // SET_SPEED 7|8@0+
    safety.chery_tiggo22_distance_bar = msg->data[2] & 0x3U;  // DISTANCE_BAR 17|2@0+
    if ((safety.chery_tiggo22_distance_bar == 3U) || (safety.chery_tiggo22_set_speed == 0U)) {
      safety.chery_tiggo22_acc_latched = false;
      pcm_cruise_check(false);
    }
  }

  if (safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_LKA_STATUS) &&
      (msg->bus == 0U) && (GET_LEN(msg) >= 3U)) {
    const bool acc_enable_raw = ((msg->data[2] >> 4U) & 1U) != 0U;
    const bool acc_off_meter = (safety.chery_tiggo22_distance_bar == 3U);
    const bool real_disengage = acc_off_meter || (safety.chery_tiggo22_set_speed == 0U);
    bool acc_effective = acc_enable_raw;

    if (acc_enable_raw) {
      safety.chery_tiggo22_acc_latched = true;
    } else if (real_disengage) {
      safety.chery_tiggo22_acc_latched = false;
    } else if (safety.chery_vehicle_stopped && safety.chery_tiggo22_acc_latched) {
      acc_effective = true;
    } else if (!safety.chery_vehicle_stopped) {
      safety.chery_tiggo22_acc_latched = acc_enable_raw;
    } else {
      // stopped and not latched: nothing to update
    }
    pcm_cruise_check(acc_effective);
  }

  if (!safety_setup.chery_tiggo22_safety && (msg->addr == CHERY_HUD) && (GET_LEN(msg) >= 5U)) {
    const bool hud_bus_ok = (msg->bus == 2U) || (safety_setup.chery_omoda_safety && (msg->bus == 0U));
    if (hud_bus_ok) {
      // T1 STOP&GO 06-12: en el Jetour T1 el modo son 3 bits (3 activo, 5 detenido, 6 pise acelerador, 7 reanuda)
      const uint8_t cruise_mode = (uint8_t)((msg->data[4] >> 2) & 0x7U);
      const uint8_t cruise_state = (uint8_t)(cruise_mode & 0x3U);
      bool cruise_engaged;
      if (safety_setup.chery_jetour_safety) {
        cruise_engaged = (cruise_mode == 3U) || (cruise_mode == 5U) || (cruise_mode == 6U) || (cruise_mode == 7U);
      } else {
        cruise_engaged = (cruise_state == 3U);
      }
      pcm_cruise_check(cruise_engaged);
    }
  }

  // Jaecoo/Omoda: WHEEL_FL 7|16@0+ and WHEEL_FR 23|16@0+, scale 0.01 kph.
  if (!safety_setup.chery_icaur_safety && (msg->addr == CHERY_WHEELSPEED_2) && (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    const uint16_t fl = (uint16_t)(((uint16_t)msg->data[0] << 8U) | msg->data[1]);
    const uint16_t fr = (uint16_t)(((uint16_t)msg->data[2] << 8U) | msg->data[3]);
    safety.chery_vehicle_stopped = (fl < 100U) && (fr < 100U);  // < 1 kph
  }

  // iCaur: ICAUR_WHEELSPEED_A 0x222 — 13-bit motorola FL/FR (byteN + top5 of byteN+1).
  if (safety_setup.chery_icaur_safety && (msg->addr == CHERY_ICAUR_WHEELSPEED_A) && (msg->bus == 0U) && (GET_LEN(msg) >= 4U)) {
    const uint16_t fl = ((uint16_t)msg->data[0] << 5U) | ((uint16_t)msg->data[1] >> 3U);
    const uint16_t fr = ((uint16_t)msg->data[2] << 5U) | ((uint16_t)msg->data[3] >> 3U);
    safety.chery_vehicle_stopped = (fl < 480U) && (fr < 480U);  // ~ old 8-bit byte < 15
  }
}

static bool chery_cam_torque_spoof_active(void) {
  return safety.controls_allowed || safety.chery_vehicle_stopped;
}

static safety_config chery_init(uint16_t param) {
  static const RxCheck chery_rx_checks_j7[] = {
    {.msg = {{CHERY_HUD, 2U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_WHEELSPEED_2, 0U, 8U, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  // T1 VOLANTE200: igual que j7 mas el EPS (sin esto el panda no lee el angulo real)
  static const RxCheck chery_rx_checks_jetour[] = {
    {.msg = {{CHERY_HUD, 2U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_WHEELSPEED_2, 0U, 8U, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_EPS, 0U, 8U, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  static const RxCheck chery_rx_checks_omoda[] = {
    {.msg = {{CHERY_HUD, 0U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_WHEELSPEED_2, 0U, 8U, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  static const RxCheck chery_rx_checks_icaur[] = {
    {.msg = {{CHERY_HUD, 2U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_ICAUR_WHEELSPEED_A, 0U, 8U, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  static const RxCheck chery_rx_checks_tiggo22[] = {
    // LKA_STATUS on PT gates controls_allowed (must be in rx_checks or rx_hook never runs).
    {.msg = {{CHERY_LKA_STATUS, 0U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_TIGGO22_METER, 0U, 8U, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{CHERY_WHEELSPEED_2, 0U, 8U, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  static const CanMsg CHERY_TX_MSGS[] = {
    {CHERY_LANE_KEEP, 0, 8, .check_relay = false},
    {CHERY_TIGGO22_LK, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 2, 8, .check_relay = false},  // mirror our spoof to cam while we block PT->cam fwd
    {CHERY_HUD, 0, 8, .check_relay = false},
    {CHERY_STEER_STATUS, 0, 8, .check_relay = false},  // Tiggo 2022-24 PT keepalive while cam 0x307 is blocked
    {CHERY_EPS, 2, 8, .check_relay = false},  // EPS spoof on cam bus (DRIVER_TORQUE forced high)
    {CHERY_PCM_BUTTONS, 0, 6, .check_relay = false},
    {CHERY_PCM_BUTTONS, 2, 6, .check_relay = false},  // camera leg (panda doesn't forward our TX 0->2)
  };
  static const CanMsg CHERY_JETOUR_TX_MSGS[] = {
    {CHERY_LANE_KEEP, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 0, 8, .check_relay = false},
    {CHERY_LKAS_INFO, 2, 8, .check_relay = false},
    {CHERY_EPS, 2, 8, .check_relay = false},
    {CHERY_GAS, 2, 8, .check_relay = false},  // T1 SALIDA 06-12: toque de acelerador solo a la camara
    {CHERY_T1_PT107, 2, 32, .check_relay = false},  // T1 SALIDA2 06-12
    {CHERY_T1_PT160, 2, 8, .check_relay = false},  // T1 SALIDA2 06-12
    {CHERY_T1_ACC, 0, 8, .check_relay = false},  // T1 PASAMANO 07-12: copia del 0x3A2 al auto
  };
  // capa 2: en 1.0 set_safety_hooks() ya deja safety.controls_allowed en false
  safety_setup.chery_omoda_safety = (param & CHERY_OMODA_SAFETY_PARAM) != 0U;
  safety_setup.chery_omoda_no_torque_spoof = (param & CHERY_OMODA_NO_TORQUE_SPOOF_PARAM) != 0U;
  safety_setup.chery_icaur_safety = (param & CHERY_ICAUR_SAFETY_PARAM) != 0U;
  safety_setup.chery_native_hud_fwd = (param & CHERY_NATIVE_HUD_FWD_PARAM) != 0U;
  safety_setup.chery_tiggo22_safety = (param & CHERY_TIGGO22_SAFETY_PARAM) != 0U;
  safety_setup.chery_jetour_safety = (param & CHERY_JETOUR_SAFETY_PARAM) != 0U;  // T1 STOP&GO 06-12
  safety.chery_t1_gas_tap_seen = false;  // T1 SALIDA 06-12
  safety.chery_t1_gas_tap_ts = 0U;
  safety.chery_t1_gas_tap_win = 50000U;
  safety.chery_t1_acc_seen = false;  // T1 PASAMANO 07-12
  safety.chery_t1_acc_ts = 0U;
  safety.chery_t1_lk_activo = false;  // T1 VOLANTE200
  safety.chery_vehicle_stopped = true;
  safety.chery_tiggo22_acc_latched = false;
  safety.chery_tiggo22_set_speed = 0U;
  safety.chery_tiggo22_distance_bar = 3U;
  safety_config ret;
  if ((param & CHERY_JETOUR_SAFETY_PARAM) != 0U) {
    ret = BUILD_SAFETY_CFG(chery_rx_checks_jetour, CHERY_JETOUR_TX_MSGS);  // T1 VOLANTE200
  } else if (safety_setup.chery_omoda_safety) {
    ret = BUILD_SAFETY_CFG(chery_rx_checks_omoda, CHERY_TX_MSGS);
  } else if (safety_setup.chery_icaur_safety) {
    ret = BUILD_SAFETY_CFG(chery_rx_checks_icaur, CHERY_TX_MSGS);
  } else if (safety_setup.chery_tiggo22_safety) {
    ret = BUILD_SAFETY_CFG(chery_rx_checks_tiggo22, CHERY_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(chery_rx_checks_j7, CHERY_TX_MSGS);
  }
  return ret;
}

static bool chery_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  // T1 VOLANTE200 09-12: revisar cada pedido de giro activo; "sin pedido" pasa siempre
  if (safety_setup.chery_jetour_safety && (msg->addr == CHERY_LANE_KEEP) && (msg->bus == 0U)) {
    if ((msg->data[1] & 0x2U) != 0U) {
      tx = chery_t1_volante_ok(chery_t1_angulo(msg));
    } else {
      safety.chery_t1_lk_activo = false;
    }
  }
  // T1 SALIDA 06-12: toque de acelerador hacia la camara solo con permiso y auto detenido
  if (((msg->addr == CHERY_GAS) || (msg->addr == CHERY_T1_PT107) || (msg->addr == CHERY_T1_PT160)) && (msg->bus == 2U)) {  // T1 SALIDA2
    tx = safety.controls_allowed && safety.chery_vehicle_stopped;
    if (tx) {
      safety.chery_t1_gas_tap_ts = microsecond_timer_get();
      if (msg->addr == CHERY_GAS) {  // T1 SALIDA22
        safety.chery_t1_gas_tap_win = ((msg->data[7] & 0x80U) != 0U) ? 50000U : 15000U;
      }
      safety.chery_t1_gas_tap_seen = true;
    }
  }
  // T1 PASAMANO 07-12: 0x3A2 al auto solo en el T1, con permiso (crucero activo) y aceleracion <= +2,0 m/s2
  if ((msg->addr == CHERY_T1_ACC) && (msg->bus == 0U)) {
    const uint16_t acc_raw = (uint16_t)(((uint16_t)msg->data[0] << 3U) | ((uint16_t)msg->data[1] >> 5U));
    tx = safety_setup.chery_jetour_safety && safety.controls_allowed && (acc_raw <= CHERY_T1_ACC_MAX_RAW);
    if (tx) {
      safety.chery_t1_acc_ts = microsecond_timer_get();
      safety.chery_t1_acc_seen = true;
    }
  }
  return tx;
}

static bool chery_fwd_hook(int bus_num, int addr) {
  bool block = false;
  // cam -> PT: block frames we re-emit on PT ourselves. LKA_STATUS (0x3A5) is
  // left to forward — the cluster uses it for the LKA-engaged indicator and
  // blocking the whole frame caused a meter error in testing.
  // Jaecoo: block cam HUD so CarController can re-emit a cleaned copy on PT.
  // Omoda/iCaur/Tiggo (native HUD fwd): leave native HUD (meter errors / no override TX).
  if (bus_num == 2) {
    // Tiggo 2022-24: passthrough cam 0x220/0x307 when OP is not engaged.
    // While engaged, block so CarController can TX our LKAS / STEER_STATUS.
    if (safety_setup.chery_tiggo22_safety && ((addr == (int)CHERY_TIGGO22_LK) ||
                                 (addr == (int)CHERY_STEER_STATUS))) {
      block = safety.controls_allowed;
    } else if ((addr == (int)CHERY_T1_ACC) && safety_setup.chery_jetour_safety && safety.controls_allowed && safety.chery_t1_acc_seen &&
               (safety_get_ts_elapsed(microsecond_timer_get(), safety.chery_t1_acc_ts) < CHERY_T1_ACC_WIN)) {
      // T1 PASAMANO 07-12: frenar el 0x3A2 de la camara SOLO mientras el Kommu manda su copia (ultimos 60 ms)
      block = true;
    } else if (addr == (int)CHERY_LANE_KEEP) {
      block = true;
    } else if ((addr == (int)CHERY_HUD) && !safety_setup.chery_omoda_safety && !safety_setup.chery_icaur_safety && !safety_setup.chery_native_hud_fwd) {
      block = true;
    } else if ((addr == (int)CHERY_LKAS_INFO) && !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else {
      block = false;
    }
  }
  // PT -> cam blocking gates our bus-2 torque spoof so the cam sees our copy:
  //   EPS (0x1D3):      blocked whenever spoof loop is active (cruise engaged OR
  //                     vehicle stopped). Passthrough is byte-identical to stock
  //                     when no tap is active, so blocking while stopped is safe.
  //   LKAS_INFO (0x394): blocked only while cruise is engaged — at standstill the
  //                     cam still needs the native frame.
  //   STEER_RELATED (0xC4): never blocked — cam's calibration watchdog cancels
  //                     LKAS without it.
  // When safety_setup.chery_omoda_no_torque_spoof is set, leave native PT->cam torque frames
  // alone so the meter still sees stock EPS/LKAS while Python spoof is disabled.
  if (bus_num == 0) {
    // T1 SALIDA 06-12: mientras el Kommu manda el toque (y 50 ms despues), no reenviar el 0xFA real a la camara
    if (((addr == (int)CHERY_GAS) || (addr == (int)CHERY_T1_PT107) || (addr == (int)CHERY_T1_PT160)) && safety.chery_t1_gas_tap_seen &&  // T1 SALIDA2
        (safety_get_ts_elapsed(microsecond_timer_get(), safety.chery_t1_gas_tap_ts) < safety.chery_t1_gas_tap_win)) {  // T1 SALIDA22
      block = true;
    } else if ((addr == (int)CHERY_EPS) && chery_cam_torque_spoof_active() && !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else if ((addr == (int)CHERY_LKAS_INFO) && safety.controls_allowed && !safety_setup.chery_omoda_no_torque_spoof) {
      block = true;
    } else {
      block = false;
    }
  }
  return block;
}

const safety_hooks chery_hooks = {
  .init = chery_init,
  .rx = chery_rx_hook,
  .tx = chery_tx_hook,
  .fwd = chery_fwd_hook,
};
