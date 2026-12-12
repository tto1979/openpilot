"""TOP: data older mapd versions left in the OSM folder (db, v*) is found and removed; the maps in offline/ stay"""
import os
import tempfile
from pathlib import Path
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd import mapd_manager


class TestMapdCleanup(OpenpilotTestCase):
  def setup_method(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.root = Path(self.tmp.name)
    self.mapd = self.root / "mapd"
    self.mapd.write_text("binary")
    self.patches = [mock.patch.object(mapd_manager.Paths, "mapd_root", return_value=str(self.root)),
                    mock.patch.object(mapd_manager, "MAPD_PATH", str(self.mapd))]
    for p in self.patches:
      p.start()
    (self.root / "offline" / "12").mkdir(parents=True)
    (self.root / "offline" / "12" / "tile").write_text("map")

  def teardown_method(self):
    for p in self.patches:
      p.stop()
    self.tmp.cleanup()

  def test_nothing_old(self):
    assert mapd_manager.get_files_for_cleanup() == [] and not mapd_manager.osm_update_required()

  def test_old_versions_removed(self):
    # "v*" is a pattern: os.path.exists on it never matched, so these were never cleaned up
    for d in ("v1.9.0/x", "db/y"):
      (self.root / d).mkdir(parents=True)
      (self.root / d / "data").write_text("old")
    assert mapd_manager.osm_update_required()
    mapd_manager.cleanup_old_osm_data(mapd_manager.get_files_for_cleanup())
    assert sorted(os.listdir(self.root)) == ["mapd", "offline"]
    assert (self.root / "offline" / "12" / "tile").read_text() == "map"
    assert not mapd_manager.osm_update_required()

  def test_missing_binary(self):
    self.mapd.unlink()
    assert mapd_manager.osm_update_required()
