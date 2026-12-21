from opendbc.car.structs import car
from opendbc.can import CANParser
from opendbc.car import Bus, create_button_events
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.chery.t1_mano import Mano
from opendbc.car.chery.values import (
  CAM_PARSER_MSGS,
  CANBUS,
  CAR,
  DBC,
  FOLLOW_RAW_TO_PERSONALITY,
  GEAR_MAP,
  ICAUR_BLINKER_LEFT,
  ICAUR_BLINKER_RIGHT,
  ICAUR_BRAKE_PRESSED,
  ICAUR_CAM_PARSER_MSGS,
  ICAUR_GAS_PRESSED,
  ICAUR_GEAR_MAP,
  ICAUR_PT_PARSER_MSGS,
  ICAUR_STEERING_PRESSED_MIN_COUNT,
  ICAUR_STEERING_PRESSED_TORQUE,
  J7_PETROL_PT_PARSER_MSGS,
  OMODA_BRAKE_PRESSURE_RAW_MAX,
  OMODA_BRAKE_PRESSURE_RAW_MIN,
  OMODA_CAM_PARSER_MSGS,
  OMODA_GEAR_MAP,
  OMODA_PT_PARSER_MSGS,
  PT_PARSER_MSGS,
  STEER_RELATED_INTERVENTION_DEG_MIN,
  TIGGO22_CAM_PARSER_MSGS,
  TIGGO22_LK_PARSER_BYPASS,
  TIGGO22_LK_PARSER_MSGS,
  TIGGO22_PT_PARSER_MSGS,
  TIGGO_DISTANCE_BAR_TO_PERSONALITY,
)

ButtonType = car.CarState.ButtonEvent.Type

# Camera HUD fields used for cruise/ADAS state (and Jaecoo HUD override TX when enabled).
_CAM_HUD_FIELDS = (
  "AEB", "CANCEL_CRUISE_UNCERTAIN", "GAS_RESUME_UNCERTAIN", "FOLLOW_DISTANCE",
  "NEW_SIGNAL_1", "PCW", "CRUISE_STATE", "GAS_OVERRIDE", "AEB_RELATED", "SET_SPEED",
  "HANDS_ON_WHEEL_STEER",
)
# Tiggo 2022-24: STEER_STATUS (0x307) fields copied from cam onto the PT spoof.
_CAM_STEER_STATUS_FIELDS = ("LKAS_AVAILABLE", "LKAS_AVAILABLE_2", "UNKNOWN", "ADAS_STATE")
_CAM_STEER_STATUS_DEFAULT = {"LKAS_AVAILABLE": 1, "LKAS_AVAILABLE_2": 0, "UNKNOWN": 0, "ADAS_STATE": 1}
JETOUR_PANDA_STOPPED_KPH = 1.0  # Match chery.h: front wheel raw values < 100 (0.01 kph/count).


def _jetour_panda_stopped(wheel_speeds) -> bool:
  return (
    wheel_speeds["WHEEL_FL"] < JETOUR_PANDA_STOPPED_KPH and
    wheel_speeds["WHEEL_FR"] < JETOUR_PANDA_STOPPED_KPH
  )


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.prev_icc = False
    self.prev_cruise = False
    self.prev_angle = 0.0
    self.t1_press_cnt = 0  # T1 TEST 06-12 (volante)
    self.t1_driver_over = False  # T1 C2
    self.t1_mano = Mano()  # T1 CURVAS 19-12
    self.t1_cede = 0.0
    self.t1_acc_mode = 0  # T1 SALIDA 06-12: modo ACC de 3 bits (lo llena el parche STOP&GO)
    self.t1_fa = None  # T1 SALIDA 06-12: copia del 0xFA real (b0, b1, b4, b5, contador)
    self.t1_pt107 = None  # T1 SALIDA2 06-12: copia del 0x107 real (32 bytes)
    self.t1_pt160 = None  # T1 SALIDA2 06-12: copia del 0x160 real (8 bytes)
    self.t1_pt_ts = [0, 0]
    self.t1_pt_quieto = [99, 99]  # ciclos sin trama nueva
    self.t1_msg_avanzo = False  # T1 SALIDA2: cartel "el vehiculo de adelante avanzo" (0x387 byte0 0x40)
    self.t1_3a2 = []  # T1 PASAMANO 07-12: tramas 0x3A2 de la camara llegadas en este ciclo (8 bytes, tal cual)
    # Exposed to CarController:
    self.pcm_button_counter = 0
    self.lkas_info_steer_related = 0.0
    self.lkas_info_raw = {"MAIN_TORQUE": 0.0, "LKAS_ENABLE": 0.0, "STEER_RELATED": 0.0, "T1_BIT13": 0.0, "T1_BITS12_11": 3.0}
    self.t1_cam_adas_state = 0
    self.steer_related_intervention = False
    self.cam_hud = {f: 0 for f in _CAM_HUD_FIELDS}
    self.cam_steer_status = dict(_CAM_STEER_STATUS_DEFAULT)
    # Live EPS snapshot — used by CarController to rebuild EPS on bus 2 byte-identical
    # to stock (panda blocks native fwd while our spoof loop is active).
    self.eps_steering_angle = 0.0
    self.eps_driver_torque = 0
    self.eps_counter = 0
    self.jetour_panda_stopped = False
    self.cruise_state = 1  # HUD CRUISE_STATE: 3=ENABLE 2=READY 1=IDLE
    # Tiggo 2022-24: TIGGO_8_ACC_ENABLE (0x3A5) flickers low at standstill while ACC still holds.
    self.tiggo22_cruise_latched = False

  def update(self, can_parsers):
    cp, cam = can_parsers[Bus.pt], can_parsers[Bus.cam]
    ret = car.CarState.new_message()
    ret.personality = -1
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5
    icaur = self.CP.carFingerprint == CAR.CHERY_ICAUR_03
    tiggo22 = self.CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024
    j7_petrol = self.CP.carFingerprint == CAR.CHERY_JAECOO_J7_PETROL
    steer_related_steer = icaur or tiggo22

    # --- Wheels / pedals / gear ---
    if icaur:
      ws_a = cp.vl["ICAUR_WHEELSPEED_A"]
      ws_b = cp.vl["ICAUR_WHEELSPEED_B"]
      # DBC signals are already m/s — do not apply KPH_TO_MS.
      self.parse_wheel_speeds(
        ret,
        ws_a["WHEEL_FL"], ws_a["WHEEL_FR"],
        ws_b["WHEEL_BL"], ws_b["WHEEL_BR"],
        unit=1.0,
      )
    else:
      wheel_speeds = cp.vl["WHEELSPEED_2"]
      self.parse_wheel_speeds(
        ret, wheel_speeds["WHEEL_FL"], wheel_speeds["WHEEL_FR"],
        cp.vl["WHEELSPEED_1"]["WHEEL_BL"], cp.vl["WHEELSPEED_1"]["WHEEL_BR"],
      )
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        self.jetour_panda_stopped = _jetour_panda_stopped(wheel_speeds)
    ret.vEgoCluster = ret.vEgo
    ret.standstill = ret.vEgoRaw < 0.01

    if steer_related_steer:
      steer = cp.vl["STEER_RELATED"]
      ret.steeringAngleDeg = max(-450.0, min(450.0, float(steer["STEERING_ANGLE"])))
      ret.steeringTorque = float(steer["DRIVER_TORQUE"])
      steer_dir = 1 if ret.steeringAngleDeg >= self.prev_angle else -1
      self.prev_angle = ret.steeringAngleDeg
      ret.steeringTorqueEps = ret.steeringTorque * steer_dir
      if icaur:
        ret.steeringPressed = self.update_steering_pressed(
          abs(ret.steeringTorque) >= ICAUR_STEERING_PRESSED_TORQUE,
          ICAUR_STEERING_PRESSED_MIN_COUNT,
        )
      else:
        ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 5, 5)
      self.eps_steering_angle = ret.steeringAngleDeg
      self.eps_driver_torque = int(steer["DRIVER_TORQUE"])
      self.eps_counter = int(steer["COUNTER"])

      if icaur:
        brake = max(0.0, min(float(cp.vl["ICAUR_BRAKE"]["BRAKE_PRESSURE"]), 1.0))
        ret.brakePressed = brake >= ICAUR_BRAKE_PRESSED
        self.brake_amount = brake if ret.brakePressed else 0.0
        ret.gasPressed = cp.vl["ICAUR_GAS"]["GAS_PEDAL_PRESSURE"] >= ICAUR_GAS_PRESSED
        ret.gearShifter = self.parse_gear_shifter(
          ICAUR_GEAR_MAP.get(int(cp.vl["ICAUR_TRANSMISSION"]["GEAR"]))
        )
      else:
        ret.gasPressed = cp.vl["GAS"]["GAS_PEDAL_PRESSURE"] > 0.01
    else:
      eps = cp.vl["EPS"]
      ret.steeringAngleDeg = float(eps["STEERING_ANGLE"])
      ret.steeringTorque = eps["DRIVER_TORQUE"]
      self.eps_steering_angle = float(eps["STEERING_ANGLE"])
      self.eps_driver_torque = int(eps["DRIVER_TORQUE"])
      self.eps_counter = int(eps["COUNTER"])
      steer_dir = 1 if ret.steeringAngleDeg >= self.prev_angle else -1
      self.prev_angle = ret.steeringAngleDeg
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        # T1 TEST 06-12 (volante): signo del torque = 0x394 bit 13 (0 izquierda, 1 derecha)
        if int(cp.vl["LKAS_INFO"]["T1_BIT13"]) == 1:
          ret.steeringTorque = -abs(ret.steeringTorque)
        else:
          ret.steeringTorque = abs(ret.steeringTorque)
      ret.steeringTorqueEps = ret.steeringTorque * steer_dir
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        # T1 TEST 06-12 (volante): no soltar por roces cortos; si por torque firme o sostenido
        _t1t = abs(ret.steeringTorque)
        self.t1_press_cnt = self.t1_press_cnt + 1 if _t1t > 5 else 0
        # T1 C2: esto solo decide cuando el Kommu suelta el volante (carcontroller)
        self.t1_driver_over = (_t1t > 12 and self.t1_press_cnt >= 5) or self.t1_press_cnt >= 30
        if self.t1_mano.activo:  # T1 CURVAS 19-12: la fuerza sostenida de la mano esta en 0x394
          _li = cp.vl["LKAS_INFO"]
          _f = float(_li["MAIN_TORQUE"]) * (-1.0 if int(_li["T1_BIT13"]) == 1 else 1.0)
          self.t1_driver_over, self.t1_cede = self.t1_mano.update(_f, self.t1_driver_over)
      # T1 C2: original — lo usa la vigilancia del conductor (toque del volante)
      ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 5, 5)
      ret.gasPressed = cp.vl["GAS"]["GAS_PEDAL_PRESSURE"] > 0.01
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        _g = cp.vl["GAS"]  # T1 SALIDA 06-12
        self.t1_fa = (int(_g["T1_FA_B0"]), int(_g["T1_FA_B1"]), int(_g["T1_FA_B4"]), int(_g["T1_FA_B5"]), int(_g["T1_FA_CNT"]))
        # T1 SALIDA2 06-12: copias frescas de 0x107 y 0x160 (None si no llegan desde hace 5 ciclos)
        for _i, (_n, _a, _len) in enumerate((("T1_PT_107", 0x107, 32), ("T1_PT_160", 0x160, 8))):
          _ts = cp.ts_nanos[_a]["B0"]
          self.t1_pt_quieto[_i] = 0 if (_ts != self.t1_pt_ts[_i] and _ts > 0) else self.t1_pt_quieto[_i] + 1
          self.t1_pt_ts[_i] = _ts
          _v = [int(cp.vl[_n][f"B{_k}"]) for _k in range(_len)] if self.t1_pt_quieto[_i] < 5 else None
          if _i == 0:
            self.t1_pt107 = _v
          else:
            self.t1_pt160 = _v
    if omoda or tiggo22 or j7_petrol:
      raw = int(cp.vl["OMODA_BRAKE"]["BRAKE_PRESSURE"] / 0.0188679)
      if raw <= OMODA_BRAKE_PRESSURE_RAW_MAX:
        self.brake_amount = raw / OMODA_BRAKE_PRESSURE_RAW_MAX
        ret.brakePressed = raw > OMODA_BRAKE_PRESSURE_RAW_MIN
      else:
        self.brake_amount = 0.0
        ret.brakePressed = False
      ret.gearShifter = self.parse_gear_shifter(OMODA_GEAR_MAP.get(int(cp.vl["OMODA_TRANSMISSION"]["GEAR"])))
    elif not icaur:
      self.brake_amount = cp.vl["BRAKE_PEDAL"]["BRAKE_PRESSURE"]
      ret.brakePressed = self.brake_amount > 0.01
      ret.gearShifter = self.parse_gear_shifter(GEAR_MAP.get(int(cp.vl["TRANSMISSION"]["GEAR"])))

    # --- Body / stalk ---
    if icaur:
      blink = int(cp.vl["ICAUR_STALK"]["BLINKER"])
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(
        3, blink in ICAUR_BLINKER_LEFT, blink in ICAUR_BLINKER_RIGHT,
      )
      # Door / seatbelt / generic toggle not reverse-engineered yet.
      ret.doorOpen = False
      ret.genericToggle = False
      ret.seatbeltUnlatched = False
    else:
      stalk = cp.vl["STALK"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(
        3, stalk["LEFT_BLINKER"], stalk["RIGHT_BLINKER"],
      )
      ret.doorOpen = bool(int(stalk["PAYLOAD391_B3"]) & 1)
      ret.genericToggle = bool(stalk["GENERIC_TOGGLE"])
      ret.seatbeltUnlatched = bool(
        cp.vl["SEATBELT_287"]["DRIVER_UNBUCKLED"] or cp.vl["SEATBELT_430"]["DRIVER_UNBUCKLED"]
      )
    ret.espDisabled = False

    # --- Cruise / HUD ---
    if tiggo22:
      # Tiggo 2022-24 HUD (0x387) is a different layout; use the dedicated meter (0x305).
      meter = cp.vl["TIGGO8PRO_2022_METER"]
      set_kph = float(meter["SET_SPEED"])
      distance_bar = int(meter["DISTANCE_BAR"])
      ret.personality = TIGGO_DISTANCE_BAR_TO_PERSONALITY.get(distance_bar, -1)
      acc_enable_raw = bool(cp.vl["LKA_STATUS"]["TIGGO_8_ACC_ENABLE"])
      acc_off_meter = distance_bar == 3  # raw 3 = ACC off on cluster
      pcm = cp.vl["PCM_BUTTONS"]
      icc_cancel = bool(pcm["ICC_TOGGLE"]) and not self.prev_icc
      # Hold cruise enabled through standstill ACC-enable flicker; clear on real driver/PCM cancel.
      real_disengage = ret.brakePressed or acc_off_meter or set_kph <= 0 or icc_cancel
      if acc_enable_raw:
        self.tiggo22_cruise_latched = True
      elif real_disengage:
        self.tiggo22_cruise_latched = False
      elif ret.standstill and self.tiggo22_cruise_latched and set_kph > 0 and not acc_off_meter:
        pass  # keep latched — stock ACC still holding set speed at standstill
      else:
        self.tiggo22_cruise_latched = acc_enable_raw
      cruise_enabled = self.tiggo22_cruise_latched
      self.cruise_state = 3 if cruise_enabled else 1
      ret.stockAeb = False
      ret.stockFcw = False
      ss_state = can_parsers[Bus.alt].message_states.get(0x307)
      if ss_state is not None and ss_state.first_seen_nanos:
        ss = can_parsers[Bus.alt].vl["STEER_STATUS"]
        self.cam_steer_status = {f: int(ss[f]) for f in _CAM_STEER_STATUS_FIELDS}
    else:
      hud = cp.vl["HUD"] if omoda else cam.vl["HUD"]
      self.cam_hud = {f: hud[f] for f in _CAM_HUD_FIELDS}
      ret.stockAeb = bool(hud["AEB"])
      ret.stockFcw = bool(hud["PCW"])
      set_kph = float(hud["SET_SPEED"])
      self.cruise_state = int(hud["CRUISE_STATE"])
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        # T1 STOP&GO 06-12: el modo del ACC son 3 bits (GAS_OVERRIDE 36|1 es el bit alto).
        # 3 activo, 5 detenido, 6 "pise acelerador", 7 reanuda: los cuatro = crucero activo.
        self.t1_acc_mode = self.cruise_state | (int(hud["GAS_OVERRIDE"]) << 2)
        self.t1_msg_avanzo = bool(hud["GAS_RESUME_UNCERTAIN"])  # T1 SALIDA2: 0x387 byte0 0x40
        if self.t1_acc_mode in (5, 6, 7):
          self.cruise_state = 3
      distance_raw = int(hud["FOLLOW_DISTANCE"])
      personality = FOLLOW_RAW_TO_PERSONALITY.get(distance_raw, -1)
      if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
        # T1 DISTANCIA 07-12: el T1 tiene 3 niveles: 1 corto = Agresiva, 2 medio = Estandar, 3 largo = Relajada
        personality = {1: 0, 2: 1, 3: 2}.get(distance_raw, -1)
      ret.personality = max(0, min(personality, 2)) if personality != -1 else -1

    ret.cruiseState.available = True
    if tiggo22:
      ret.cruiseState.enabled = cruise_enabled
    else:
      ret.cruiseState.enabled = self.cruise_state == 3
    ret.cruiseState.speed = ret.cruiseState.speedCluster = set_kph * CV.KPH_TO_MS if set_kph > 0 else 0.0
    ret.cruiseState.standstill = ret.standstill and ret.cruiseState.enabled
    ret.cruiseState.nonAdaptive = False

    # --- PCM buttons ---
    if icaur:
      self.pcm_button_counter = 0
      ret.buttonEvents = []
    else:
      pcm = cp.vl["PCM_BUTTONS"]
      self.pcm_button_counter = int(pcm["COUNTER"])
      icc, cruise_btn = bool(pcm["ICC_TOGGLE"]), bool(pcm["CRUISE_BUTTON"])
      ret.buttonEvents = (
        create_button_events(icc, self.prev_icc, {1: ButtonType.altButton2}) +
        create_button_events(cruise_btn, self.prev_cruise, {1: ButtonType.mainCruise})
      )
      self.prev_icc, self.prev_cruise = icc, cruise_btn

    # --- ADAS / LKAS state used by CarController ---
    self.lkas_info_steer_related = float(cp.vl["LKAS_INFO"]["STEER_RELATED"])
    # T1 TEST 06-12: foto completa del 0x394 real para copiarlo tal cual a la camara
    _li = cp.vl["LKAS_INFO"]
    self.lkas_info_raw = {k: float(_li[k]) for k in ("MAIN_TORQUE", "LKAS_ENABLE", "STEER_RELATED", "T1_BIT13", "T1_BITS12_11")}
    # T1 TEST 06-12 (manos): estado del TJA de la camara. 4 = TJA activo (lineas azules)
    _t1ss = cam.message_states.get(0x307)
    if _t1ss is not None and _t1ss.first_seen_nanos:
      self.t1_cam_adas_state = int(cam.vl["STEER_STATUS"]["ADAS_STATE"])
    if self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      # T1 PASAMANO 07-12: TODAS las 0x3A2 nuevas de la camara en este ciclo, en orden de llegada
      _va = cam.vl_all["T1_ACC_3A2"]
      _n = min(len(_va[f"B{_k}"]) for _k in range(8))
      self.t1_3a2 = [bytes(int(_va[f"B{_k}"][_j]) & 0xFF for _k in range(8)) for _j in range(_n)]
    # Jaecoo: STEER_RELATED angle raw>=36000 is a status code (decoded ≈342.7°), not road angle.
    # iCaur/Tiggo22: same bits are real degrees — rely on DRIVER_TORQUE via steeringPressed instead.
    self.steer_related_intervention = (
      False if (steer_related_steer or self.CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV) else  # T1 TOPE360
      float(cp.vl["STEER_RELATED"]["STEERING_ANGLE"]) >= STEER_RELATED_INTERVENTION_DEG_MIN
    )

    return ret

  @staticmethod
  def get_can_parsers(CP):
    parsers = {Bus.pt: CarState.get_can_parser(CP), Bus.cam: CarState.get_cam_can_parser(CP)}
    if CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      parsers[Bus.alt] = CarState.get_tiggo22_lk_parser(CP)
    return parsers

  @staticmethod
  def get_can_parser(CP):
    if CP.carFingerprint == CAR.CHERY_OMODA_5:
      msgs = OMODA_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_ICAUR_03:
      msgs = ICAUR_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      msgs = TIGGO22_PT_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_JAECOO_J7_PETROL:
      msgs = J7_PETROL_PT_PARSER_MSGS
    else:
      msgs = PT_PARSER_MSGS
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      # T1 SALIDA2 06-12: leer 0x107 y 0x160 sin que su falta pueda invalidar el CAN (frecuencia nan = no se vigila)
      msgs = list(msgs) + [("T1_PT_107", float("nan")), ("T1_PT_160", float("nan"))]
    parser = CANParser(DBC[CP.carFingerprint]["pt"], msgs, CANBUS.main_bus)
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      parser.message_states[0x360].ignore_alive = True
    return parser

  @staticmethod
  def get_cam_can_parser(CP):
    if CP.carFingerprint == CAR.CHERY_OMODA_5:
      msgs = OMODA_CAM_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_ICAUR_03:
      msgs = ICAUR_CAM_PARSER_MSGS
    elif CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024:
      return CANParser(DBC[CP.carFingerprint]["pt"], TIGGO22_CAM_PARSER_MSGS, CANBUS.tiggo22_cam_bus)
    else:
      msgs = CAM_PARSER_MSGS
    if CP.carFingerprint == CAR.CHERY_JETOUR_T1_IDM_PHEV:
      # T1 TEST 06-12 (manos): leer STEER_STATUS 0x307 de la camara SIN que pueda invalidar el CAN
      _p = CANParser(DBC[CP.carFingerprint]["pt"], list(msgs) + [("STEER_STATUS", float("nan")), ("T1_ACC_3A2", float("nan"))], CANBUS.cam_bus)  # T1 PASAMANO
      _p.message_states[0x307].ignore_counter = True
      _p.message_states[0x307].ignore_checksum = True
      _p.message_states[0x3A2].ignore_counter = True  # T1 PASAMANO 07-12
      _p.message_states[0x3A2].ignore_checksum = True
      return _p
    return CANParser(DBC[CP.carFingerprint]["pt"], msgs, CANBUS.cam_bus)

  @staticmethod
  def get_tiggo22_lk_parser(CP):
    parser = CANParser(DBC[CP.carFingerprint]["pt"], TIGGO22_LK_PARSER_MSGS, CANBUS.tiggo22_lk_bus)
    for addr in TIGGO22_LK_PARSER_BYPASS:
      if addr in parser.message_states:
        parser.message_states[addr].ignore_counter = True
        parser.message_states[addr].ignore_checksum = True
    return parser
