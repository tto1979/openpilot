"""TOP: process conditions that follow toggles while manager runs"""
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.manager.process_config import fleetmanager, managed_processes


class TestProcessConfigTop(OpenpilotTestCase):
  def test_fleetmanager_follows_toggle(self):
    # M3: read on every manager loop (manager used to decide once at its start), onroad and offroad
    params = Params()
    CP = car.CarParams.new_message()
    for on in (True, False, True):
      params.put_bool("fleetmanager", on, block=True)
      for started in (False, True):
        assert fleetmanager(started, params, CP) == on
    assert managed_processes["fleetmanager"].should_run(False, params, CP)
    params.put_bool("fleetmanager", False, block=True)
    assert not managed_processes["fleetmanager"].should_run(False, params, CP)
