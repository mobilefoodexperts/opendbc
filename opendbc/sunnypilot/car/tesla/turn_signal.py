"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Turn signal (Tesla HW1, experimental): the AP1 ECU sends DAS_bodyControls (0x3E9) to the car twice a second. It has a
request for the turn signal, left at none in every log so far. While openpilot wants the turn signal on, it passes the
message on itself: each real frame once, with left or right and "commanded lane change" as the reason. When it no longer
wants it, the real frames go through again and ask for none. tesla_legacy.h refuses anything else on the panda side.

Whether a car with HW1 listens to it is not known yet: that is what the parked test in PitStop is for. The Model X does not say
whether its lights blink (carState has the lever), so the driver has to look. The idea comes from
BogGyver's Tesla fork, khiles/GF and CarrotPilot, which do it on other Teslas.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.values import CANBUS

BODY_CONTROLS_ADDR = 0x3E9
PARAM = "TurnSignal"  # in CarControlSP.params: 0 none, 1 left, 2 right, plus TEST while parked
NONE, LEFT, RIGHT = 0, 1, 2
TEST = 10
REASON = 6  # DAS_ACTIVE_COMMANDED_LANE_CHANGE
STOPPED_BELOW_MS = 0.1
MAX_COPIES = 50  # 25 s without a pause, inside the panda's limit


def request_from_params(params) -> int:
  for p in params:
    if p.key == PARAM:
      try:
        return int(bytes(p.value).decode() if isinstance(p.value, (bytes, bytearray)) else p.value)
      except (TypeError, ValueError):
        return NONE
  return NONE


def parked(CS) -> bool:
  """In Park and stopped. carState.standstill is no use here: on HW1 it only says that cruise holds the car."""
  return CS.gearShifter == structs.CarState.GearShifter.park and abs(CS.vEgoRaw) < STOPPED_BELOW_MS


def body_controls_checksum(dat: bytes | bytearray) -> int:
  return (sum(dat[:7]) + (BODY_CONTROLS_ADDR & 0xFF) + (BODY_CONTROLS_ADDR >> 8)) & 0xFF


class TurnSignalRelay:
  def __init__(self, packer):
    self.packer = packer
    self.last_real_ts = 0
    self.copies = 0

  def create_copy(self, body_controls: dict[str, float], direction: int) -> CanData:
    values = {**body_controls, "DAS_turnIndicatorRequest": direction, "DAS_turnIndicatorRequestReason": REASON}
    dat = bytearray(self.packer.make_can_msg("DAS_bodyControls", CANBUS.party, values)[1])
    dat[7] = body_controls_checksum(dat)
    return CanData(BODY_CONTROLS_ADDR, bytes(dat), CANBUS.party)

  def update(self, CS, request: int, lat_active: bool) -> list[CanData]:
    real_ts = CS.body_controls_ts
    if real_ts == 0 or real_ts == self.last_real_ts:
      return []
    self.last_real_ts = real_ts

    test = request in (TEST + LEFT, TEST + RIGHT)
    direction = request - TEST if test else request
    allowed = parked(CS.out) if test else lat_active
    # the ECU's own request, and its own steering, always win
    if direction not in (LEFT, RIGHT) or not allowed or CS.out.stockLkas or CS.autopark or \
       int(CS.body_controls["DAS_turnIndicatorRequest"]) != NONE:
      self.copies = 0
      return []
    if self.copies >= MAX_COPIES:
      return []  # stays off until the request ends
    self.copies += 1
    return [self.create_copy(CS.body_controls, direction)]
