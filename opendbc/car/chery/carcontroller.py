import math

from opendbc.car.structs import car
from opendbc.can.packer import CANPacker

from opendbc.car import DT_CTRL
from opendbc.car.chery import cherycan
from opendbc.car.chery.values import (
  CANBUS,
  AUTORESUME_BURST_FRAMES,
  AUTORESUME_CYCLE_S,
  CAR,
  CarControllerParams,
  DBC,
  EPS_SPOOF_STEP,
  EPS_TAP_FRAMES,
  EPS_TAP_PERIOD_FRAMES,
  EPS_TAP_TORQUE,
  HUD_STEP,
  ICAUR_DISABLE_TORQUE_SPOOF,
  ICAUR_DRIVER_OVERRIDE_ENABLED,
  ICAUR_LKAS_CMD_DEADBAND_DEG,
  ICAUR_OVERRIDE_EXIT,
  ICAUR_OVERRIDE_EXIT_FRAMES,
  ICAUR_OVERRIDE_INSTANT_TORQUE,
  ICAUR_OVERRIDE_OPPOSING_TORQUE,
  LANE_KEEP_STEP,
  LKAS_INFO_STEP,
  OMODA_DISABLE_HUD_OVERRIDE,
  OMODA_DISABLE_TORQUE_SPOOF,
  OMODA_PCM_DISABLE_RES_CYCLE_S,
  ICAUR_DISABLE_HUD_OVERRIDE,
  TIGGO_DISABLE_TORQUE_SPOOF,
  TIGGO_DISABLE_HUD_OVERRIDE,
  Tiggo22SteerLimits,
  lowpass_steer_cmd,
)
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_std_steer_angle_limits

ButtonType = car.CarState.ButtonEvent.Type

_TIGGO_PLATFORMS = (CAR.CHERY_TIGGO_8_PRO_2025, CAR.CHERY_TIGGO_8_PRO_2022_2024)
_JETOUR_T1_PHEV = CAR.CHERY_JETOUR_T1_IDM_PHEV

# T1 MANDO 19-12: la camara gana solo si frena fuerte (y suelta cuando afloja)
T1_EMERGENCIA_ON = -1.5  # m/s2
T1_EMERGENCIA_OFF = -1.0  # m/s2
T1_SUBE = 0.06  # m/s2 por trama (50 por segundo): 3 m/s3
T1_ARRANQUE = 0.5  # m/s2: primer pedido al salir de parado (la camara arranca con 0,2)

# T1 SIN TOPES 20-12: misma regla que el BYD Atto 3 de sunnypilot, sin tabla propia
T1_ANGULO_MAX = 360.0  # grados: maximo que acepta el panda (el BYD usa 390)
T1_FUERZA_MAX = 3.0 + 9.81 * 0.06  # m/s2 de costado (MAX_LATERAL_ACCEL de opendbc)
T1_PASO_MAX = 5.0  # T1 SIN TOPES 20-12: grados por mensaje (50 por segundo), igual que el BYD de sunnypilot. El panda acepta 6


def t1_tope_angulo(CS) -> float:
  """Angulo maximo del volante para no pasar T1_FUERZA_MAX a esta velocidad (geometria medida del T1)."""
  v = max(CS.out.vEgo, CS.out.vEgoRaw, 1.0)
  return min(math.degrees(T1_FUERZA_MAX / (v * v) * 41.44 * (1 + 0.0016 * v * v)), T1_ANGULO_MAX)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])
    self.last_apply_angle: float | None = None
    self.prev_brake_pressed = False
    self.prev_cruise_enabled = False
    self.prev_cruise_state = 3
    self.omoda_pcm_disable_pending = False
    self.omoda_pcm_disable_recovery = False  # Omoda: pcmDisable at standstill → RES until cruise on
    self.omoda_pcm_disable_idle_seen = False  # saw CRUISE_STATE=IDLE before first RES
    self.omoda_pcm_disable_burst_left = 0
    self.omoda_pcm_disable_last_burst_frame = -10_000

    # ACC arming + auto-resume from standstill state.
    self.acc_armed = False
    self.autoresume_burst_left = 0
    self.autoresume_last_burst_frame = -10_000
    self.autoresume_burst_idx = 0  # alternates RES (even) / SET (odd)
    self.hud_counter = 0
    self.eps_spoof_counter = 0
    self.t1_espera_tope = True  # T1 VOLANTE200: solto el volante y todavia no volvio a estar dentro del tope
    self.t1_ref = None  # T1 TEST 06-12 (manos)
    self.t1_toque_hasta = 0
    self.t1_resume_cnt = 0  # T1 SALIDA 06-12
    self.t1_tap_left = 0
    self.t1_tap_next = 0
    self.t1_avanzo = False  # T1 SALIDA2: la camara mostro "el vehiculo de adelante avanzo" en esta parada
    self.t1_cnt = [0, 0, 0]  # T1 SALIDA2: contadores propios de 0xFA, 0x107, 0x160
    self.t1_vio7 = 0  # T1 SALIDA21: ciclos seguidos con la camara en modo 7 durante el toque
    self.t1_soltar = 0  # T1 SALIDA21: ciclos de "pie levantado" al terminar el toque
    import os as _os  # T1 PASAMANO 07-12: interruptor = archivo /data/t1_pasamano_activo
    self.t1_pasamano = CP.carFingerprint == _JETOUR_T1_PHEV and _os.path.exists("/data/t1_pasamano_activo")
    self.t1_long_gracia = 0  # T1 LONG 07-12: tramas de la camara sin tocar despues de salir de una parada
    self.t1_salida_real = False  # T1 PARADA 12-12: hubo toque del Kommu o acelero el conductor en esta parada
    # T1 SALIDA LEAD 12-12: interruptor = archivo /data/t1_salida_lead_activo
    self.t1_salida_lead = CP.carFingerprint == _JETOUR_T1_PHEV and _os.path.exists("/data/t1_salida_lead_activo")
    # T1 PASO C 17-12: el Kommu manda la velocidad, la camara queda de seguridad. Interruptor: /data/t1_paso_c_activo
    self.t1_paso_c = CP.carFingerprint == _JETOUR_T1_PHEV and _os.path.exists("/data/t1_paso_c_activo")
    # T1 MANDO 19-12: el Kommu decide parar, salir y acelerar; la camara solo emergencias. Interruptor: /data/t1_mando_activo
    self.t1_mando = CP.carFingerprint == _JETOUR_T1_PHEV and CP.openpilotLongitudinalControl and _os.path.exists("/data/t1_mando_activo")
    self.t1_camino = CP.carFingerprint == _JETOUR_T1_PHEV and _os.path.exists("/data/t1_camino_activo")  # T1 CAMINO 20-12
    self.t1_emergencia = False
    self.t1_c_ult = None  # T1 PASO C: ultimo pedido mandado al auto (para subir sin tirones)
    self.t1_sm = None
    self.t1_lead_dmin = 1e9
    self.t1_lead_cnt = 0
    self.t1_lead_frame = 0
    self.eps_spoof_armed = False  # latched on first cam-spoof frame to sync with PT counter
    self.eps_tap_active_for = 0   # frames remaining on the current HOW-suppression tap
    # iCaur steer override latch (pressed / firm yank / opposing torque)
    self.icaur_steer_override = False
    self.icaur_override_clear = 0
    self.tiggo22_lk_counter = 0
    self.steer_status_counter = 0
    self.apply_torque_last = 0

  @staticmethod
  def _driver_opposes_lkas(CS, cmd_angle_deg: float) -> bool:
    """True when |T| is high and driver torque opposes the LKAS angle command."""
    cmd_delta = cmd_angle_deg - CS.out.steeringAngleDeg
    if abs(cmd_delta) <= ICAUR_LKAS_CMD_DEADBAND_DEG:
      return False
    cmd_dir = 1 if cmd_delta > 0 else -1

    driver_torque = abs(CS.out.steeringTorque)
    if driver_torque < ICAUR_OVERRIDE_OPPOSING_TORQUE:
      return False

    driver_dir = CS.out.steeringTorqueEps
    if driver_dir == 0:
      return False
    driver_dir = 1 if driver_dir > 0 else -1
    return driver_dir != cmd_dir

  def _update_icaur_steer_override(self, CS, lat_active: bool, cmd_angle_deg: float) -> bool:
    """Latch on pressed, firm yank, or opposing LKAS; exit on low torque hysteresis."""
    if not ICAUR_DRIVER_OVERRIDE_ENABLED:
      self.icaur_steer_override = False
      self.icaur_override_clear = 0
      return False

    driver_torque = abs(CS.out.steeringTorque)
    if not lat_active:
      self.icaur_steer_override = False
      self.icaur_override_clear = 0
      return False

    # pressed: CarState 1-frame |T|>=PRESSED (7). instant: |T|>=20. opposing: |T|>=10 curve-safe.
    wants_override = (
      CS.out.steeringPressed
      or driver_torque >= ICAUR_OVERRIDE_INSTANT_TORQUE
      or self._driver_opposes_lkas(CS, cmd_angle_deg)
    )

    if self.icaur_steer_override:
      if driver_torque <= ICAUR_OVERRIDE_EXIT:
        self.icaur_override_clear += 1
        if self.icaur_override_clear >= ICAUR_OVERRIDE_EXIT_FRAMES:
          self.icaur_steer_override = False
          self.icaur_override_clear = 0
          self.last_apply_angle = CS.out.steeringAngleDeg
      else:
        self.icaur_override_clear = 0
    elif wants_override:
      self.icaur_steer_override = True
      self.icaur_override_clear = 0
    return self.icaur_steer_override

  def _compute_apply_angle(self, CS, actuators, steer_req):
    if not steer_req:
      return CS.out.steeringAngleDeg
    meas = CS.out.steeringAngleDeg
    prev = self.last_apply_angle if self.last_apply_angle is not None else meas
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:  # T1 VOLANTE200: siempre, tambien en el primer mensaje
      # T1 C2: suavizado extra en ciudad contra el vaiven de 2-3 grados (3 Hz <=20 km/h -> 10 Hz >=50 km/h)
      _kph = CS.out.vEgo * 3.6
      _f = 3.0 + 7.0 * min(max((_kph - 20.0) / 30.0, 0.0), 1.0)
      _a = math.exp(-2.0 * math.pi * _f * 0.02)
      filtered = _a * prev + (1.0 - _a) * actuators.steeringAngleDeg
      filtered += CS.t1_cede * (meas - filtered)  # T1 CURVAS 19-12: con mano firme acompania al volante
      # T1 SIN TOPES 20-12: solo el maximo segun la velocidad y el paso por mensaje. Al tomar el volante, prev = volante real
      _tope = t1_tope_angulo(CS)
      _obj = min(max(filtered, -_tope), _tope)
      self.last_apply_angle = float(min(max(_obj, prev - T1_PASO_MAX), prev + T1_PASO_MAX))
      return self.last_apply_angle
    else:
      filtered = lowpass_steer_cmd(actuators.steeringAngleDeg, self.last_apply_angle)
    self.last_apply_angle = apply_std_steer_angle_limits(
      filtered, prev, CS.out.vEgo, meas, True, CarControllerParams.ANGLE_LIMITS,
    )
    return self.last_apply_angle

  def _update_acc_armed(self, CS):
    """Arm when stock ACC is on; disarm on explicit driver intent."""
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5

    # Omoda arms even at standstill (pcmDisable recovery relies on it). Jaecoo/Tiggo keep
    # the original "arm only while moving" behavior to avoid standstill button injection.
    if CS.out.cruiseState.enabled and (omoda or not CS.out.standstill):
      self.acc_armed = True

    if omoda:
      if self.prev_cruise_state == 3 and CS.cruise_state == 1 and CS.out.standstill:
        self.omoda_pcm_disable_recovery = True
        self.omoda_pcm_disable_pending = False
        self._omoda_pcm_disable_recovery_started()
      if self.prev_cruise_enabled and not CS.out.cruiseState.enabled:
        self.omoda_pcm_disable_pending = True
        if CS.out.standstill:
          self.omoda_pcm_disable_recovery = True
          self.omoda_pcm_disable_pending = False
          self._omoda_pcm_disable_recovery_started()
      if CS.out.cruiseState.enabled:
        self.omoda_pcm_disable_pending = False
        self.omoda_pcm_disable_recovery = False
        self.omoda_pcm_disable_idle_seen = False
        self.omoda_pcm_disable_burst_left = 0
      elif self.omoda_pcm_disable_pending and CS.out.standstill:
        self.omoda_pcm_disable_recovery = True
        self.omoda_pcm_disable_pending = False
        self._omoda_pcm_disable_recovery_started()

    brake_edge = CS.out.brakePressed and not self.prev_brake_pressed
    icc_press = any(be.pressed and be.type == ButtonType.altButton2 for be in CS.out.buttonEvents)
    if brake_edge or icc_press:
      self.acc_armed = False
      if omoda:
        self.omoda_pcm_disable_pending = False
        self.omoda_pcm_disable_recovery = False
        self.omoda_pcm_disable_idle_seen = False
        self.omoda_pcm_disable_burst_left = 0
    self.prev_brake_pressed = CS.out.brakePressed
    self.prev_cruise_enabled = CS.out.cruiseState.enabled
    self.prev_cruise_state = CS.cruise_state

  def _omoda_pcm_disable_recovery_started(self):
    # Allow first RES as soon as stock PCM reports CRUISE_STATE=IDLE at standstill.
    self.omoda_pcm_disable_idle_seen = False
    self.omoda_pcm_disable_last_burst_frame = self.frame - int(OMODA_PCM_DISABLE_RES_CYCLE_S / DT_CTRL)
    self.omoda_pcm_disable_burst_left = 0

  def _auto_resume(self, CS, can_sends):
    """Periodic RES/SET at standstill. Omoda: RES-only repeat after pcmDisable until cruise on."""
    omoda = self.CP.carFingerprint == CAR.CHERY_OMODA_5
    omoda_recovery = (
      omoda and self.omoda_pcm_disable_recovery
      and not CS.out.cruiseState.enabled and CS.out.standstill
    )

    if omoda_recovery:
      if CS.out.brakePressed:
        return
      # Wait for stock PCM to drop to IDLE (~1s after stop); then keep RES until ENABLE (3).
      if CS.cruise_state == 1:
        self.omoda_pcm_disable_idle_seen = True
      if not self.omoda_pcm_disable_idle_seen or CS.cruise_state == 3:
        return
      elapsed = (self.frame - self.omoda_pcm_disable_last_burst_frame) * DT_CTRL
      if self.omoda_pcm_disable_burst_left == 0 and elapsed >= OMODA_PCM_DISABLE_RES_CYCLE_S:
        self.omoda_pcm_disable_burst_left = AUTORESUME_BURST_FRAMES
        self.omoda_pcm_disable_last_burst_frame = self.frame
      if self.omoda_pcm_disable_burst_left > 0 and self.frame % 2 == 0:
        ctr = (CS.pcm_button_counter + 1) % 16
        can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 0, "RES_BUTTON"))
        can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 2, "RES_BUTTON"))
        self.omoda_pcm_disable_burst_left -= 1
      return

    # Omoda never uses the Jaecoo RES/SET standstill alternation — only pcmDisable recovery above.
    # iCaur has no PCM_BUTTONS (0x360) on the bus — do not inject Jaecoo button frames.
    # Tiggo 8 (2025 + 2022-24): no stop-and-go button or pedal injection.
    # Jetour 0x360 is event-driven; don't send resume buttons before its TX path is verified.
    if omoda or self.CP.carFingerprint in (CAR.CHERY_ICAUR_03, _JETOUR_T1_PHEV):
      return
    if self.CP.carFingerprint in (CAR.CHERY_TIGGO_8_PRO_2022_2024, CAR.CHERY_TIGGO_8_PRO_2025):
      return

    hard_disarm = self.CP.openpilotLongitudinalControl or not self.acc_armed
    if hard_disarm or not CS.out.standstill or CS.out.brakePressed:
      self.autoresume_burst_left = 0
      if hard_disarm:
        self.autoresume_burst_idx = 0
      return

    elapsed = (self.frame - self.autoresume_last_burst_frame) * DT_CTRL
    if self.autoresume_burst_left == 0 and elapsed >= AUTORESUME_CYCLE_S:
      self.autoresume_burst_left = AUTORESUME_BURST_FRAMES
      self.autoresume_last_burst_frame = self.frame

    if self.autoresume_burst_left > 0 and self.frame % 2 == 0:
      button = "CRUISE_BUTTON" if self.autoresume_burst_idx % 2 else "RES_BUTTON"
      ctr = (CS.pcm_button_counter + 1) % 16
      can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 0, button))
      can_sends.append(cherycan.create_pcm_button(self.packer, ctr, 2, button))
      self.autoresume_burst_left -= 1
      if self.autoresume_burst_left == 0:
        self.autoresume_burst_idx += 1

  def _t1_gas_tap(self, CC, CS, can_sends):
    """T1 SALIDA 06-12: toque corto de acelerador SOLO a la camara para que el ACC original salga de la parada."""
    # T1 SALIDA2 06-12: disparo con el cartel de la camara, contador propio y 0x107/0x160 como un pisoton real
    modo = getattr(CS, "t1_acc_mode", 0)
    parado6 = CC.enabled and CS.out.standstill and modo == 6
    if not parado6:
      self.t1_avanzo = False
    elif getattr(CS, "t1_msg_avanzo", False):
      self.t1_avanzo = True
    copias = CS.t1_fa is not None and getattr(CS, "t1_pt107", None) is not None and getattr(CS, "t1_pt160", None) is not None
    libre = CC.enabled and not CS.out.brakePressed and not CS.out.gasPressed and copias
    # T1 SALIDA SIN CARTEL 07-12: ademas del cartel 0x40, sirve "resume" del Kommu seguido 1 s (80 ciclos + los 20 de siempre)
    _res_ok = libre and parado6 and CC.cruiseControl.resume
    self.t1_res_largo = getattr(self, "t1_res_largo", 0) + 1 if _res_ok else 0
    quiere = _res_ok and (self.t1_avanzo or self.t1_res_largo >= 80)
    if self.t1_mando:
      parado6 = CC.enabled and CS.out.standstill and modo in (5, 6)  # T1 MANDO: tambien en los primeros 3 s de parado
      self.t1_res_largo = self.t1_res_largo + 1 if libre and parado6 and CC.cruiseControl.resume else 0
      quiere = self.t1_res_largo >= 3  # T1 MANDO: el plan ya confirmo la salida, no hay nada que esperar
    # T1 SALIDA LEAD 12-12: tambien sale apenas el Kommu ve que el de adelante se va, sin esperar cartel ni resume
    se_fue = self._t1_se_fue(parado6) if self.t1_salida_lead and not self.t1_mando else False  # T1 MANDO: decide el plan
    quiere = quiere or (libre and parado6 and se_fue)
    self.t1_resume_cnt = self.t1_resume_cnt + 1 if quiere else 0
    if quiere and (se_fue or self.t1_mando):
      self.t1_resume_cnt = max(self.t1_resume_cnt, 20)  # T1 SALIDA LEAD: sin la espera de 0,2 s
    if self.t1_tap_left == 0 and self.t1_resume_cnt >= 20 and self.frame >= self.t1_tap_next:
      self.t1_tap_left = 30  # 0,3 s
      self.t1_salida_real = True  # T1 PARADA 12-12
      self.t1_tap_next = self.frame + 300  # como mucho un toque cada 3 s
      self.t1_cnt = [CS.t1_fa[4], CS.t1_pt107[30] & 0xF, CS.t1_pt160[6] & 0xF]
      self.t1_vio7 = 0  # T1 SALIDA21
      self.t1_soltar = 0
    # T1 SALIDA21 06-12: pisar hasta que la camara confirme el modo 7 (3 ciclos), y despues soltar prolijo
    sigue = libre and CS.out.standstill and modo in ((3, 5, 6, 7) if self.t1_mando else (3, 6, 7))
    if self.t1_tap_left > 0:
      if not sigue:
        self.t1_tap_left = 0  # freno, acelerador, desconexion, auto andando o ACC apagado: cortar ya
        self.t1_soltar = 0
        return
      self.t1_vio7 = self.t1_vio7 + 1 if modo == 7 else 0
      if self.t1_vio7 >= 3:
        self.t1_tap_left = 0  # la camara ya acepto la salida: soltar
        self.t1_soltar = 2  # T1 SALIDA22b: entrega corta
      else:
        self.t1_cnt = [(c + 1) & 0xF for c in self.t1_cnt]
        can_sends.append(cherycan.create_t1_gas_tap2(CS.t1_fa, self.t1_cnt[0]))
        can_sends.append(cherycan.create_t1_pt107(CS.t1_pt107, self.t1_cnt[1]))
        can_sends.append(cherycan.create_t1_pt160(CS.t1_pt160, self.t1_cnt[2]))
        self.t1_tap_left -= 1
        if self.t1_tap_left == 0:
          self.t1_soltar = 2  # T1 SALIDA22b: entrega corta
        return
    if self.t1_soltar > 0:
      if not (libre and CS.out.standstill):
        self.t1_soltar = 0
        return
      self.t1_cnt = [(c + 1) & 0xF for c in self.t1_cnt]
      can_sends.append(cherycan.create_t1_gas_tap2(CS.t1_fa, self.t1_cnt[0], pedal=0))
      can_sends.append(cherycan.create_t1_pt107(CS.t1_pt107, self.t1_cnt[1], pisado=False))
      can_sends.append(cherycan.create_t1_pt160(CS.t1_pt160, self.t1_cnt[2], demanda=0))
      self.t1_soltar -= 1

  def _t1_se_fue(self, parado6):
    """T1 SALIDA LEAD 12-12: True si el auto de adelante (radarState del Kommu) se esta yendo."""
    try:
      if self.t1_sm is None:
        from openpilot.cereal import messaging  # 1.0: cereal esta dentro de openpilot
        self.t1_sm = messaging.SubMaster(["radarState"])
      self.t1_sm.update(0)
    except Exception:
      return False
    if not parado6:
      self.t1_lead_dmin = 1e9
      self.t1_lead_cnt = 0
      return False
    if self.t1_sm.updated["radarState"]:
      self.t1_lead_frame = self.frame
      l = self.t1_sm["radarState"].leadOne
      ok = False
      if l.present and l.dRel > 0:  # 1.0: antes se llamaba status
        self.t1_lead_dmin = min(self.t1_lead_dmin, l.dRel)
        ok = l.vLead * 3.6 >= 1.0 and l.dRel >= self.t1_lead_dmin + 0.5
      self.t1_lead_cnt = self.t1_lead_cnt + 1 if ok else 0
    elif self.frame - self.t1_lead_frame > 20:
      self.t1_lead_cnt = 0  # sin datos nuevos del de adelante hace 0,2 s: no disparar
    return self.t1_lead_cnt >= 3

  def _t1_pasamano(self, CC, CS, can_sends):
    """T1 PASAMANO 07-12 (PRUEBA 1): con el Kommu activo, pasar al auto una copia IDENTICA del 0x3A2 de la camara."""
    if not self.t1_pasamano:
      return
    if not (CC.enabled and CS.out.cruiseState.enabled and not CS.out.brakePressed):
      return  # sin Kommu, sin crucero o con freno: no mandar nada (el panda deja pasar el de la camara)
    for d in getattr(CS, "t1_3a2", []):
      if self.CP.openpilotLongitudinalControl:
        d = self._t1_long_3a2(CC, CS, d)  # T1 LONG 07-12
      can_sends.append(cherycan.create_t1_acc_3a2(d))

  def _t1_long_3a2(self, CC, CS, d):
    """T1 LONG 07-12: con la camara controlando (0x13) el auto recibe el MAS PRUDENTE entre la camara y el Kommu.
    Detenido (0x16), 3 s despues de salir, conductor acelerando (0x15) u otro estado: la de la camara sin tocar."""
    estado = d[1] & 0x1F
    if self.t1_mando:
      return self._t1_mando_3a2(CC, CS, d, estado)  # T1 MANDO 19-12
    # T1 PARADA 12-12: los 3 s de la camara sola solo despues de una salida de verdad (toque o conductor),
    # no en cada micro-parada (eso armaba el frena-avanza-frena)
    if CS.out.gasPressed and CS.out.standstill:
      self.t1_salida_real = True
    if self.t1_paso_c:
      return self._t1_paso_c_3a2(CC, CS, d, estado)  # T1 PASO C 17-12
    if estado == 0x16:
      if self.t1_salida_real:
        self.t1_long_gracia = 150  # 3 s (la camara manda 50 por segundo)
      return d
    if self.t1_long_gracia > 0:
      self.t1_long_gracia -= 1
      if self.t1_long_gracia == 0:
        self.t1_salida_real = False
      return d
    if not CS.out.standstill and CS.out.vEgo > 3.0:
      self.t1_salida_real = False  # ya anda: la proxima parada empieza de cero
    if estado != 0x13 or not CC.longActive or CS.out.gasPressed:
      return d
    acc_cam = ((d[0] << 3) | (d[1] >> 5)) * 0.005 - 5.0
    acc_kommu = min(max(float(CC.actuators.accel), -3.5), 2.0)
    if acc_kommu >= acc_cam:
      return d  # la camara es la mas prudente: va la suya, identica
    return cherycan.t1_3a2_con_accel(d, acc_kommu)

  def _t1_mando_3a2(self, CC, CS, d, estado):
    """T1 MANDO 19-12: con la camara controlando (0x13) manda siempre el Kommu.
    Parado y sin salida decidida: "detenido" (0x16), que es lo que deja al auto retenido de verdad.
    La camara gana solo en emergencia. Detenido por ella (0x16), conductor acelerando (0x15) u otro estado: la suya sin tocar."""
    acc_cam = ((d[0] << 3) | (d[1] >> 5)) * 0.005 - 5.0
    if estado != 0x13 or not CC.longActive or CS.out.gasPressed:
      self.t1_emergencia = False
      self.t1_c_ult = None if estado == 0x16 else acc_cam
      return d
    if CS.out.standstill and not CC.cruiseControl.resume:
      self.t1_emergencia = False
      self.t1_c_ult = None
      return cherycan.t1_3a2_retenido(d)
    acc_kommu = min(max(float(CC.actuators.accel), -3.5), 2.0)
    if acc_cam <= T1_EMERGENCIA_ON:
      self.t1_emergencia = True
    elif acc_cam > T1_EMERGENCIA_OFF:
      self.t1_emergencia = False
    if self.t1_emergencia and acc_cam < acc_kommu:
      self.t1_c_ult = acc_cam
      return d
    tope = T1_ARRANQUE if self.t1_c_ult is None else self.t1_c_ult + T1_SUBE  # sube sin tirones, baja sin demora
    acc_kommu = min(acc_kommu, tope)
    self.t1_c_ult = acc_kommu
    return cherycan.t1_3a2_con_accel(d, acc_kommu)

  def _t1_paso_c_3a2(self, CC, CS, d, estado):
    """T1 PASO C 17-12: el Kommu manda; la camara gana solo si frena firme (<= -0,5) y mas que el Kommu.
    Detenido (0x16), conductor acelerando (0x15) u otro estado: la de la camara sin tocar, como siempre."""
    acc_cam = ((d[0] << 3) | (d[1] >> 5)) * 0.005 - 5.0
    acc_kommu = min(max(float(CC.actuators.accel), -3.5), 2.0)
    manda_kommu = False
    if estado == 0x16:
      if self.t1_salida_real:
        self.t1_long_gracia = 150  # 3 s (la camara manda 50 por segundo)
    elif self.t1_long_gracia > 0:
      self.t1_long_gracia -= 1
      if self.t1_long_gracia == 0:
        self.t1_salida_real = False
      # salida: el Kommu puede salir mas rapido que la camara, nunca frenar menos que ella
      manda_kommu = estado == 0x13 and CC.longActive and not CS.out.gasPressed and acc_kommu > acc_cam > -0.5
    else:
      if not CS.out.standstill and CS.out.vEgo > 3.0:
        self.t1_salida_real = False  # ya anda: la proxima parada empieza de cero
      if estado == 0x13 and CC.longActive and not CS.out.gasPressed:
        manda_kommu = not (acc_cam <= -0.5 and acc_cam < acc_kommu)  # camara = seguridad
    if not manda_kommu:
      self.t1_c_ult = acc_cam
      return d
    if not CS.out.standstill and CS.out.vEgo > 3.0:
      acc_kommu = min(acc_kommu, acc_cam + 0.8)  # andando: nunca mas de +0,8 por encima de la camara
    base = acc_cam if self.t1_c_ult is None else max(self.t1_c_ult, acc_cam)
    acc_kommu = min(acc_kommu, base + 0.04)  # sube como mucho 0,04 por trama (2 m/s3): sin tirones
    self.t1_c_ult = acc_kommu
    return cherycan.t1_3a2_con_accel(d, acc_kommu)

  def _torque_spoof_disabled(self) -> bool:
    fp = self.CP.carFingerprint
    return (
      (fp == CAR.CHERY_OMODA_5 and OMODA_DISABLE_TORQUE_SPOOF) or
      (fp in _TIGGO_PLATFORMS and TIGGO_DISABLE_TORQUE_SPOOF) or
      (fp == CAR.CHERY_ICAUR_03 and ICAUR_DISABLE_TORQUE_SPOOF)
    )

  def _cam_torque_spoof_active(self, CS) -> bool:
    """Feed bus-2 torque spoofs while parked or while cruise is on.

    Pre-arms the camera path at standstill so you can engage ACC/LKAS in the
    driveway and see HOW / LKAS-fault on the meter without another drive. For Jetour,
    also match panda's wider front-wheel stop predicate so EPS is never blocked without
    a replacement while rolling below 1 km/h.
    """
    if self._torque_spoof_disabled():
      return False
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      return CS.jetour_panda_stopped or CS.out.cruiseState.enabled
    return CS.out.standstill or CS.out.cruiseState.enabled

  def _update_tiggo22(self, CC, CS, steer_req, can_sends) -> None:
    """Generate the Tiggo 2022-24 PT replacements only while openpilot is engaged."""
    if self.frame % LANE_KEEP_STEP == 0:
      if CC.enabled:
        requested_torque = int(round(CC.actuators.torque * Tiggo22SteerLimits.STEER_MAX)) if steer_req else 0
        self.apply_torque_last = apply_driver_steer_torque_limits(
          requested_torque, self.apply_torque_last, CS.out.steeringTorqueEps, Tiggo22SteerLimits,
        )
        can_sends.append(cherycan.create_tiggo22_lane_keep_command(
          self.packer, self.apply_torque_last, steer_req, self.tiggo22_lk_counter, CANBUS.main_bus,
        ))
        self.tiggo22_lk_counter = (self.tiggo22_lk_counter + 1) % 16
      else:
        self.apply_torque_last = 0

    if CC.enabled and self.frame % HUD_STEP == 0:
      can_sends.append(cherycan.create_steer_status_spoof(
        self.packer, self.steer_status_counter, CS.cam_steer_status, CANBUS.main_bus,
      ))
      self.steer_status_counter = (self.steer_status_counter + 1) % 16

  def _t1_toque(self, CS, CC, steer_req):
    """T1 TEST 06-12 (manos): copia real del 0x394 + toque suave cada 6 s con TJA activo y Kommu manejando."""
    raw = dict(CS.lkas_info_raw)
    if CS.t1_cam_adas_state != 4:
      self.t1_ref = None
      self.t1_toque_hasta = 0
      return raw
    if self.t1_ref is None or raw["MAIN_TORQUE"] >= 90:
      self.t1_ref = self.frame  # TJA recien activo (lineas azules) o toque real del conductor
    if not (CC.latActive and steer_req):
      self.t1_toque_hasta = 0
      return raw
    if self.frame >= self.t1_toque_hasta and (self.frame - self.t1_ref) * DT_CTRL >= 6.0:
      self.t1_toque_hasta = self.frame + int(0.5 / DT_CTRL)
      self.t1_ref = self.frame
    if self.frame < self.t1_toque_hasta:
      raw["MAIN_TORQUE"] = max(raw["MAIN_TORQUE"], 120.0)
    return raw

  def update(self, CC, CS, now_nanos):
    del now_nanos
    can_sends = []

    cam_spoof = self._cam_torque_spoof_active(CS)

    lat_active = CC.latActive and not CS.out.standstill
    icaur = self.CP.carFingerprint == CAR.CHERY_ICAUR_03
    if icaur:
      driver_over = self._update_icaur_steer_override(CS, lat_active, CC.actuators.steeringAngleDeg)
    else:
      driver_over = CS.out.steeringPressed or CS.steer_related_intervention
      if self.CP.carFingerprint == _JETOUR_T1_PHEV:
        driver_over = CS.t1_driver_over or CS.steer_related_intervention  # T1 C2: no soltar por roces
    steer_req = lat_active and not driver_over
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      # T1 VOLANTE200: despues de soltar, no retomar con el volante mas alla del tope (tiraba hacia afuera de la curva)
      if not steer_req:
        self.t1_espera_tope = True
      elif abs(CS.out.steeringAngleDeg) <= t1_tope_angulo(CS):
        self.t1_espera_tope = False
      steer_req = steer_req and not self.t1_espera_tope

    apply_angle = CS.out.steeringAngleDeg
    tiggo22 = self.CP.carFingerprint == CAR.CHERY_TIGGO_8_PRO_2022_2024

    if tiggo22:
      self._update_tiggo22(CC, CS, steer_req, can_sends)
    else:
      # LANE_KEEP normally at 50 Hz; while iCaur is overriding, TX STEER_REQ=0 every
      # frame so EPS never sees a gap that looks like "still requesting".
      send_lane_keep = (self.frame % LANE_KEEP_STEP == 0) or (icaur and self.icaur_steer_override)
      if send_lane_keep:
        if self.frame % LANE_KEEP_STEP == 0:
          apply_angle = self._compute_apply_angle(CS, CC.actuators, steer_req)
        if not steer_req:
          apply_angle = CS.out.steeringAngleDeg
          self.last_apply_angle = apply_angle
        can_sends.append(cherycan.create_lane_keep_command(
          self.packer, apply_angle, steer_req, CS.out.steeringAngleDeg,
        ))

    if self.frame % LKAS_INFO_STEP == 0:
      # Bus-2 mirror only when cruise is engaged. At standstill (cruise off) we let
      # panda forward the native LKAS_INFO PT->cam — injecting a stale spoof there
      # makes the cam see MAIN_TORQUE>0 with LKAS inactive, which the meter flags.
      if self.CP.carFingerprint == _JETOUR_T1_PHEV:
        # T1 TEST 06-12: copia fiel del 0x394 real hacia la camara (antes: torque inventado y bits 11-13 en 0)
        if CS.out.cruiseState.enabled:
          can_sends.append(cherycan.create_lkas_info_passthrough(self.packer, self._t1_toque(CS, CC, steer_req)))
      elif not self._torque_spoof_disabled():
        can_sends.extend(cherycan.create_lkas_info_torque_spoof(
          self.packer, steer_req, steer_req,
          steer_related=CS.lkas_info_steer_related,
          apply_spoof_offset=not driver_over,
          inject_on_cam=CS.out.cruiseState.enabled,
        ))

    if self.frame % HUD_STEP == 0 and not (
        (self.CP.carFingerprint == CAR.CHERY_OMODA_5 and OMODA_DISABLE_HUD_OVERRIDE) or
        (self.CP.carFingerprint == CAR.CHERY_ICAUR_03 and ICAUR_DISABLE_HUD_OVERRIDE) or
        (self.CP.carFingerprint in _TIGGO_PLATFORMS and TIGGO_DISABLE_HUD_OVERRIDE) or
        self.CP.carFingerprint == _JETOUR_T1_PHEV
    ):
      can_sends.append(cherycan.create_hud_override(self.packer, CS.cam_hud, self.hud_counter))
      self.hud_counter = (self.hud_counter + 1) % 16

    # While cam_spoof is active, panda blocks native EPS PT->cam (see chery_fwd_hook).
    # Re-emit EPS on bus 2 byte-identical to stock: real STEERING_ANGLE + real
    # DRIVER_TORQUE + self-incrementing counter (synced once to PT). To suppress the
    # hands-on-wheel warning we overlay a brief "tap" override every few seconds while
    # LKAS is actively asking — mimics the natural light hand touch (T~12) the camera
    # uses to reset its HOW timer.
    if cam_spoof:
      if not self.eps_spoof_armed:
        self.eps_spoof_counter = CS.eps_counter
        self.eps_spoof_armed = True
        self.eps_tap_active_for = 0
      if self.frame % EPS_SPOOF_STEP == 0:
        self.eps_spoof_counter = (self.eps_spoof_counter + 1) % 16

        driver_torque = CS.eps_driver_torque
        if steer_req and not driver_over:
          if self.eps_tap_active_for > 0:
            driver_torque = EPS_TAP_TORQUE
            self.eps_tap_active_for -= 1
          elif self.frame % EPS_TAP_PERIOD_FRAMES == 0:
            self.eps_tap_active_for = EPS_TAP_FRAMES - 1
            driver_torque = EPS_TAP_TORQUE
        else:
          self.eps_tap_active_for = 0

        can_sends.append(cherycan.create_eps_passthrough(
          self.packer,
          steering_angle_deg=CS.eps_steering_angle,
          driver_torque=driver_torque,
          counter=self.eps_spoof_counter,
        ))
    else:
      self.eps_spoof_armed = False
      self.eps_tap_active_for = 0

    self._update_acc_armed(CS)
    self._auto_resume(CS, can_sends)
    if self.CP.carFingerprint == _JETOUR_T1_PHEV:
      self._t1_gas_tap(CC, CS, can_sends)  # T1 SALIDA 06-12
      self._t1_pasamano(CC, CS, can_sends)  # T1 PASAMANO 07-12

    new_actuators = CC.actuators.as_builder()
    if tiggo22:
      new_actuators.torque = self.apply_torque_last / Tiggo22SteerLimits.STEER_MAX
      new_actuators.torqueOutputCan = self.apply_torque_last
    else:
      new_actuators.steeringAngleDeg = apply_angle
    self.frame += 1
    return new_actuators, can_sends
