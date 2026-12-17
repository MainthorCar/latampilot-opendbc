#!/usr/bin/env python3
import unittest
from types import SimpleNamespace

from opendbc.car.chery.carcontroller import CarController
from opendbc.car.chery.carstate import _jetour_panda_stopped
from opendbc.car.chery.cherycan import create_lkas_info_torque_spoof
from opendbc.car.chery.values import CAR, DBC
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser


class TestCheryTorqueSpoof(unittest.TestCase):
  def test_jetour_stop_predicate_matches_panda_threshold(self):
    self.assertTrue(_jetour_panda_stopped({"WHEEL_FL": 0.99, "WHEEL_FR": 0.0}))
    self.assertFalse(_jetour_panda_stopped({"WHEEL_FL": 1.0, "WHEEL_FR": 0.99}))

  def test_jetour_eps_copy_follows_panda_stop_gate(self):
    controller = CarController.__new__(CarController)
    controller.CP = SimpleNamespace(carFingerprint=CAR.CHERY_JETOUR_T1_IDM_PHEV)
    state = SimpleNamespace(
      jetour_panda_stopped=True,
      out=SimpleNamespace(standstill=False, cruiseState=SimpleNamespace(enabled=False)),
    )

    self.assertTrue(controller._cam_torque_spoof_active(state))

    state.jetour_panda_stopped = False
    self.assertFalse(controller._cam_torque_spoof_active(state))

    state.out.cruiseState.enabled = True
    self.assertTrue(controller._cam_torque_spoof_active(state))

  def test_mirrored_lkas_info_shares_contiguous_counter(self):
    dbc = DBC[CAR.CHERY_JETOUR_T1_IDM_PHEV]["pt"]
    packer = CANPacker(dbc)
    cam_parser = CANParser(dbc, [("LKAS_INFO", 0)], 2)
    previous_counter = None

    for frame in range(18):
      messages = create_lkas_info_torque_spoof(
        packer, lkas_enable=False, spoof_active=False, inject_on_cam=True,
      )
      # capa 3: T1 TEST 05-12 sin copia en PT (0x394 choca con el del EPS en bus 0); solo va a la camara
      self.assertEqual([2], [msg[2] for msg in messages])

      cam_parser.update([(frame, [messages[0]])])
      cam_counter = int(cam_parser.vl["LKAS_INFO"]["COUNTER"])

      if previous_counter is not None:
        self.assertEqual((previous_counter + 1) % 16, cam_counter)
      previous_counter = cam_counter


if __name__ == "__main__":
  unittest.main()
