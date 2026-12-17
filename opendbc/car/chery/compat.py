"""Ayudas que Kommu agregaba en opendbc/car/__init__.py. Quedan aca para no tocar archivos de comma (capa 2)."""
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData


def dbc_dict(pt: str, radar: str | None) -> dict:
  out = {Bus.pt: pt}
  if radar is not None:
    out[Bus.radar] = radar
  return out


def make_can_msg(addr: int, dat: bytes, bus: int) -> CanData:
  return CanData(addr, dat, bus)


# --- Documentacion de autos estilo Kommu (en Kommu estaba en docs_definitions.py) ---
from dataclasses import dataclass
from opendbc.car.docs_definitions import CarDocs as _CarDocs, CarHarness, CarParts

CUSTOM_CAR_PARTS = CarParts.common([CarHarness.custom])


@dataclass
class CarDocs(_CarDocs):
  variant: str | None = None
  kommu_supported: bool | None = None
  acc_low_speed: bool | None = None
  acc_speed_range: str | None = None
  acc_stop_and_go: bool | None = None
  lkc_torque: str | None = None
  lkc_speed_range: str | None = None
  max_steering_angle: str | None = None
