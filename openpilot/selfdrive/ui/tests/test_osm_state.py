"""TOP: map download state as mapd writes it: anything malformed shows as nothing, it doesn't crash the panel or opview"""
import json

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings.osm_common import OsmState


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key))

  def put(self, key, value, block=False):
    self.values[key] = value

  def put_bool(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


def osm(**values) -> OsmState:
  state = object.__new__(OsmState)  # no Params, no threads
  vars(state).update(params=FakeParams(**values), mem_params=FakeParams(), download_start=None)
  return state


class TestOsmState(OpenpilotTestCase):
  def test_progress(self):
    assert osm(OSMDownloadProgress={"total_files": 4, "downloaded_files": 1}).progress() == (4, 1)
    assert osm(OSMDownloadProgress=json.dumps({"total_files": 4, "downloaded_files": 4})).progress() == (4, 4)
    for bad in ("[1, 2]", "7", "null", "{", [1], {"total_files": "x"}, {"total_files": float("inf")}, {"total_files": [1]}):
      assert osm(OSMDownloadProgress=bad).progress() == (0, 0), bad

  def test_state_cleared_with_another_country(self):
    # TOP (B-35): left until the panel's next refresh, a US state was downloaded with the new country if the download
    # was asked for first
    params = FakeParams(OsmLocationName="US", OsmStateName="CA", OsmStateTitle="California")
    state = osm()
    vars(state).update(params=params)
    state.set_country("United States", "US")
    assert params.values["OsmStateName"] == "CA"
    state.set_country("Taiwan", "TW")
    values = params.values
    assert values["OsmLocationName"] == "TW" and "OsmStateName" not in values and "OsmStateTitle" not in values

  def test_last_downloaded(self):
    assert osm(OsmDownloadedDate="1765500000.5").last_downloaded() == 1765500000.5
    for bad in ("inf", "nan", "1e20", "-5", "0", "x", None):
      assert osm(OsmDownloadedDate=bad).last_downloaded() is None, bad
      assert osm(OsmDownloadedDate=bad).status_text() == "", bad
