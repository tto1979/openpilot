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

  def test_binary_path_never_removed(self):
    # TOP (F-74): a missing binary added its path to the cleanup: a directory there was removed with all in it
    self.mapd.unlink()
    self.mapd.mkdir()
    (self.mapd / "keep").write_text("x")
    assert str(self.mapd) not in mapd_manager.get_files_for_cleanup()
    mapd_manager.cleanup_old_osm_data(mapd_manager.get_files_for_cleanup())
    assert (self.mapd / "keep").read_text() == "x"

  def test_cleanup_that_fails(self):
    # TOP (F-74): an exception stopped mapd_manager before OsmDbUpdatesCheck was cleared: a crash loop, no maps
    for d in ("v1/x", "db/y"):
      (self.root / d).mkdir(parents=True)
    store = {"OsmDbUpdatesCheck": True, "OsmLocationName": "TW", "OsmStateName": "All"}
    fake = mock.MagicMock()
    fake.get_bool.side_effect = lambda k, *a, **kw: bool(store.get(k))
    fake.get.side_effect = lambda k, *a, **kw: store.get(k)
    fake.put_bool.side_effect = lambda k, v, *a, **kw: store.__setitem__(k, v)
    real_rmtree = mapd_manager.shutil.rmtree

    def rmtree(path, **kw):
      if path.rstrip("/").endswith("v1"):  # listed as v1 and v1/
        raise PermissionError(path)
      real_rmtree(path)

    with mock.patch.object(mapd_manager, "params", fake), mock.patch.object(mapd_manager, "mem_params", mock.MagicMock()), \
         mock.patch.object(mapd_manager.shutil, "rmtree", side_effect=rmtree):
      mapd_manager.update_osm_db()
    assert store["OsmDbUpdatesCheck"] is False  # the download was still asked for
    assert (self.root / "v1").exists() and not (self.root / "db").exists()  # the rest removed
