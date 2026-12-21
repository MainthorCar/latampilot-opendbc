"""T1 CURVAS 19-12: ceder el volante a la mano en el Jetour T1. Interruptor: /data/t1_curvas_activo
Fuerza sostenida = 0x394 MAIN_TORQUE (signo bit 13); 0x1D3 solo marca tirones.
Mano firme: el pedido acompania al volante real (no pelea). Mano fuerte: suelta del todo. Al aflojar, retoma de a poco."""
import os

INTERRUPTOR = "/data/t1_curvas_activo"


class Mano:
  CEDE = (130.0, 230.0)       # desde / hasta donde pasa de mandar el Kommu a mandar la mano
  CEDE_MAX = 0.85             # sin soltar, siempre queda algo de guia hacia el pedido
  SUELTA = 350.0              # suelta del todo
  SUELTA_TIRON = 150.0        # con un tiron claro en 0x1D3, suelta con menos
  FLOJA = 110.0               # mano floja: puede retomar
  T_RETOMA = 0.3              # s de mano floja antes de retomar
  T_VUELTA = 0.8              # s para volver de la mano al pedido del Kommu
  TAU = 0.10                  # s

  def __init__(self, dt=0.01):
    self.dt = dt
    self.activo = os.path.exists(INTERRUPTOR)
    self.f = 0.0
    self.cede = 0.0
    self.suelto = False
    self.t_floja = 0.0

  def update(self, fuerza, tiron):
    """fuerza: 0x394 con signo. tiron: regla de siempre de 0x1D3. Devuelve (suelta, cuanto cede de 0 a 1)."""
    self.f += (fuerza - self.f) * self.dt / (self.TAU + self.dt)
    a = abs(self.f)
    if a > self.SUELTA or (tiron and a > self.SUELTA_TIRON):
      self.suelto, self.t_floja = True, 0.0
    elif self.suelto:
      self.t_floja = self.t_floja + self.dt if a < self.FLOJA and not tiron else 0.0
      if self.t_floja >= self.T_RETOMA:
        self.suelto = False
    d, h = self.CEDE
    w = 1.0 if self.suelto else self.CEDE_MAX * min(max((a - d) / (h - d), 0.0), 1.0)
    self.cede = max(w, self.cede - self.dt / self.T_VUELTA)
    return self.suelto, self.cede
