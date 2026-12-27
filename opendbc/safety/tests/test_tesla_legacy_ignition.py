#!/usr/bin/env python3
# CAN ignition rules for the legacy Tesla Model S/X (HW1), see ignition.h
import unittest

import opendbc.safety.tests.common as common


class TestTeslaLegacyIgnition(common.SafetyTestBase):
  DBC = "tesla_can"
  SAFETY_MODEL = None
  TX_MSGS: list = []

  def _gtw_status(self, counter, drive_rail, bus=0):
    return self.packer.make_can_msg_safety("GTW_status", bus, {"GTW_statusCounter": counter, "GTW_driveRailReq": drive_rail})

  def test_gtw_status_counter_gated(self):
    for bus in (0, 1):
      for i in range(16):
        self.safety.init_tests()
        self.safety.ignition_can_hook(self._gtw_status(i, 1, bus))
        self.assertFalse(self.safety.get_ignition_can())
        self.safety.ignition_can_hook(self._gtw_status((i + 1) % 16, 1, bus))
        self.assertTrue(self.safety.get_ignition_can())
        self.safety.ignition_can_hook(self._gtw_status((i + 2) % 16, 0, bus))
        self.assertFalse(self.safety.get_ignition_can())

  def test_gtw_status_both_buses(self):
    # GTW_status on bus 0 and bus 1 with independent counters: each bus is tracked on its own
    self.safety.init_tests()
    for i in range(4):
      drive = i >= 1
      self.safety.ignition_can_hook(self._gtw_status(i, int(drive), 0))
      self.safety.ignition_can_hook(self._gtw_status((i + 7) % 16, int(drive), 1))
      self.assertEqual(drive, self.safety.get_ignition_can())
    self.safety.ignition_can_hook(self._gtw_status(4, 0, 0))
    self.assertFalse(self.safety.get_ignition_can())

  def test_gtw_status_wrong_counter(self):
    self.safety.init_tests()
    self.safety.ignition_can_hook(self._gtw_status(0, 1))
    self.safety.ignition_can_hook(self._gtw_status(5, 1))
    self.assertFalse(self.safety.get_ignition_can())

  def test_sdm1(self):
    # SDM1 (0x201) on bus 0 or 2 is treated as ignition on (see docs/TESLA_HW1_FORK_BUILD.md)
    for bus in (0, 2):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self.packer.make_can_msg_safety("SDM1", bus, {}))
      self.assertTrue(self.safety.get_ignition_can())


if __name__ == "__main__":
  unittest.main()
