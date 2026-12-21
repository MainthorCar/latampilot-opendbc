"""T1 RADAR 20-12: los tres autos que marca el sistema del propio Jetour T1 (llegan por la linea de la camara, bus 2)
se pasan a openpilot como puntos de radar. openpilot los usa solo si coinciden con el auto que ve la camara
(radard: match_vision_to_track), salvo casi parado (< 4 m/s), igual que en Toyota, Hyundai, etc.
  0x3ED objeto 1 = auto adelante en mi carril | 0x3FA objeto 1 = carril izquierdo, objeto 2 = carril derecho
  Cada objeto 3 bytes: bit 23 hay objeto, bits 22..19 tipo, bits 18..11 distancia x0,5 m, bits 10..0 costado (x-1000)*0,05 m (+ izquierda)
  No traen velocidad: se calcula con la pendiente de la distancia en los ultimos 0,6 s.
Interruptor: /data/t1_radar_activo (sin el archivo queda como antes: sin radar)."""
import os
from collections import deque
from opendbc.car import structs
from opendbc.car.interfaces import RadarInterfaceBase

RadarData = structs.RadarData
INTERRUPTOR = "/data/t1_radar_activo"
BUS_CAMARA = 2
MSG_CENTRO = 0x3ED
MSG_COSTADOS = 0x3FA
VENTANA = 0.6        # s de historia para la velocidad
MIN_MUESTRAS = 6     # 0,3 s a 20 Hz antes de publicar un objeto
SALTO = 3.0          # m: si la distancia salta mas que esto (o 25 %), es otro auto
V_MAX = 30.0         # m/s: velocidad relativa maxima creible
COSTADO_MAX = 1.2   # m: solo se publica si esta casi derecho adelante (probado en 12 viajes: con 2,0 m o sin limite tomaba autos estacionados)


def leer_objeto(dat, k):
  if len(dat) < k + 3:
    return None
  x = (dat[k] << 16) | (dat[k + 1] << 8) | dat[k + 2]
  if not (x >> 23) & 1:
    return None
  d = ((x >> 11) & 0xFF) * 0.5
  if d <= 0.0:
    return None
  return (x >> 19) & 0xF, d, ((x & 0x7FF) - 1000) * 0.05


class Objeto:
  def __init__(self):
    self.hist = deque()
    self.tipo = None
    self.punto = None

  def limpiar(self):
    self.hist.clear()
    self.tipo = None
    self.punto = None

  def actualizar(self, t, obj, nuevo_id):
    """t en s. Devuelve el punto de radar o None."""
    if obj is None:
      self.limpiar()
      return None
    tipo, d, y = obj
    if self.hist:
      d_prev = self.hist[-1][1]
      if tipo != self.tipo or abs(d - d_prev) > max(SALTO, 0.25 * d_prev) or t - self.hist[-1][0] > 0.3:
        self.limpiar()
    self.tipo = tipo
    self.hist.append((t, d))
    while self.hist and t - self.hist[0][0] > VENTANA:
      self.hist.popleft()
    if len(self.hist) < MIN_MUESTRAS:
      return None
    ts = [p[0] for p in self.hist]
    ds = [p[1] for p in self.hist]
    tm = sum(ts) / len(ts)
    dm = sum(ds) / len(ds)
    den = sum((a - tm) ** 2 for a in ts)
    if den <= 0.0:
      return None
    v = sum((a - tm) * (b - dm) for a, b in zip(ts, ds, strict=True)) / den
    v = min(max(v, -V_MAX), V_MAX)
    if self.punto is None:
      self.punto = RadarData.RadarPoint()
      self.punto.trackId = nuevo_id()
    self.punto.dRel = d   # desde el frente del auto
    self.punto.yRel = y   # izquierda positivo, igual que openpilot
    self.punto.vRel = v
    return self.punto


class RadarInterface(RadarInterfaceBase):
  """Chery: sin radar propio. En el Jetour T1, con el interruptor, usa los objetos del sistema del auto."""

  def __init__(self, CP):
    super().__init__(CP)
    self.t1 = "JETOUR_T1" in str(CP.carFingerprint) and os.path.exists(INTERRUPTOR)
    self.objetos = [Objeto(), Objeto(), Objeto()]  # centro, izquierda, derecha

  def _nuevo_id(self):
    self.track_id += 1
    return self.track_id

  def update(self, can_strings):
    if not self.t1:
      return super().update(can_strings)
    hubo = False
    for entry in can_strings:
      t = entry[0] * 1e-9
      for address, dat, src in entry[1]:
        if src != BUS_CAMARA:
          continue
        if address == MSG_CENTRO:
          self.objetos[0].actualizar(t, leer_objeto(dat, 0), self._nuevo_id)
        elif address == MSG_COSTADOS:
          self.objetos[1].actualizar(t, leer_objeto(dat, 0), self._nuevo_id)
          self.objetos[2].actualizar(t, leer_objeto(dat, 3), self._nuevo_id)
          hubo = True  # los dos mensajes llegan juntos a 20 Hz: se publica con el segundo
    if not hubo:
      return None
    ret = RadarData()
    ret.points = [o.punto for o in self.objetos if o.punto is not None and abs(o.punto.yRel) <= COSTADO_MAX]
    return ret
