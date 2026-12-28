import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR, LEGACY_CARS
from opendbc.sunnypilot.car.interfaces import has_bsm


class TestTeslaLegacyCarState(unittest.TestCase):
  def _state(self, msg: str, values: dict):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_X_HW1, gen_empty_fingerprint(), [], True, False, False)
    CP_SP = structs.CarParamsSP()
    CI = CarInterface(CP, CP_SP)
    packer = CANPacker("tesla_can")
    for i in range(1, 5):
      CS, _ = CI.update([(int(i * 1e7), [packer.make_can_msg(msg, 0, values)])])
    return CS

  def test_door_open(self):
    # the parser upper-cases DBC value names, so the DBC's "open" is compared as "OPEN"
    for door in ("DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE"):
      with self.subTest(door=door):
        self.assertTrue(self._state("GTW_carState", {door: 1}).doorOpen)
    self.assertFalse(self._state("GTW_carState", {}).doorOpen)

  def test_brake_matches_panda(self):
    # tesla_legacy.h: only NOT_APPLIED (1) counts as released
    for status in range(4):
      with self.subTest(status=status):
        self.assertEqual(status != 1, self._state("BrakeMessage", {"driverBrakeStatus": status}).brakePressed)

  def test_blind_spots_only_claimed_where_read(self):
    for car in LEGACY_CARS:
      with self.subTest(car=car):
        CP = CarInterface.get_non_essential_params(car)
        self.assertEqual(car == CAR.TESLA_MODEL_S_HW1, has_bsm(CP, structs.CarParamsSP()))
    self.assertTrue(has_bsm(CarInterface.get_non_essential_params(CAR.TESLA_MODEL_3), structs.CarParamsSP()))

  def test_model_x_has_no_blind_spot_flags(self):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_X_HW1, gen_empty_fingerprint(), [], True, False, False)
    packer = CANPacker("tesla_can")
    for near, expected in ((None, (False, False)), ("PARK_sdiFrontLeftCorner", (False, False)), ("PARK_sdiFrontRightCorner", (False, False))):
      with self.subTest(near=near):
        CI = CarInterface(CP, structs.CarParamsSP())
        front = {f"PARK_sdiFront{s}": 500 for s in ("LeftCorner", "Left", "LeftCenter", "RightCenter", "Right", "RightCorner")}
        rear = {f"PARK_sdiRear{s}": 500 for s in ("LeftCorner", "Left", "LeftCenter", "RightCenter", "Right", "RightCorner")}
        if near is not None:
          front[near] = 150
        for i in range(1, 6):
          msgs = [packer.make_can_msg("PARK_sdiFront", 0, front), packer.make_can_msg("PARK_sdiRear", 0, rear)]
          CS, _ = CI.update([(int(i * 4e7), msgs)])
        self.assertEqual(expected, (CS.leftBlindspot, CS.rightBlindspot))


if __name__ == "__main__":
  unittest.main()
