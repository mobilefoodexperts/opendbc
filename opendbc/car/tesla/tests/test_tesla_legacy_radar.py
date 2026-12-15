import unittest

from opendbc.car import structs
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.radar_interface import RadarInterface
from opendbc.car.tesla.values import CAR


class TestTeslaLegacyBoschRadar(unittest.TestCase):
  def _ri(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_X_HW1)
    RI = RadarInterface(CP, structs.CarParamsSP())
    assert RI.bosch_radar and RI.rcp is not None
    return RI

  def test_silent_radar_reports_error_not_stale_tracks(self):
    RI = self._ri()
    # pretend a frame with a lead was received earlier
    stale = structs.RadarData()
    stale.points = [structs.RadarData.RadarPoint(dRel=30.0, trackId=1)]
    RI.last_radar_data = stale

    outputs = [RI.update([]) for _ in range(20)]
    published = [rr for rr in outputs if rr is not None]
    assert len(published) == 4  # 20 Hz from a 100 Hz loop
    for rr in published:
      assert rr.errors.canError
      assert len(rr.points) == 0
