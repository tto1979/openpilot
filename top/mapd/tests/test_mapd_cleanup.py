"""TOP: data older mapd versions left in the OSM folder (db, v*) is found and removed; the maps in offline/ stay"""
import hashlib
import os
import tempfile
from pathlib import Path
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd import mapd_installer, mapd_manager


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key, *a, **kw):
    return self.values.get(key)

  def get_bool(self, key, *a, **kw):
    return bool(self.values.get(key))

  def put(self, key, value, *a, **kw):
    self.values[key] = value

  def put_bool(self, key, value, *a, **kw):
    self.values[key] = value


class TestMapdCleanup(OpenpilotTestCase):
  def setup_method(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.root = Path(self.tmp.name)
    self.mapd = self.root / "mapd"
    self.mapd.write_text("binary")
    self.mapd.chmod(0o755)
    # the one TOP ships, as far as mapd_ok() goes (B-32)
    self.patches = [mock.patch.object(mapd_manager.Paths, "mapd_root", return_value=str(self.root)),
                    mock.patch.object(mapd_manager, "MAPD_PATH", str(self.mapd)),
                    mock.patch.object(mapd_installer, "MAPD_SHA256", hashlib.sha256(b"binary").hexdigest())]
    mapd_installer._hash_cache.clear()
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

  def test_binary_not_ours(self):
    # TOP (B-32): the alert goes by mapd_ok(): a binary there but not runnable, or another one, passed isfile
    assert not mapd_manager.osm_update_required()
    self.mapd.chmod(0o644)
    assert mapd_manager.osm_update_required()
    self.mapd.chmod(0o755)
    self.mapd.write_text("another")
    assert mapd_manager.osm_update_required()

  def test_hash_once_per_file(self):
    # TOP (B-32): read every second for the alert, the binary is hashed again only when it changed
    real = mapd_installer.mapd_sha256
    with mock.patch.object(mapd_installer, "mapd_sha256", side_effect=real) as sha:
      for _ in range(3):
        assert mapd_installer.mapd_ok(str(self.mapd))
      assert sha.call_count == 1
      self.mapd.write_text("changed")
      assert not mapd_installer.mapd_ok(str(self.mapd)) and sha.call_count == 2

  def test_cleanup_lists_the_top_level(self):
    # TOP (B-36): every file under an old db was listed first (minutes for its tiles), then stat'ed after its folder went
    for d in ("v1.9.0/a/b", "db/c"):
      (self.root / d).mkdir(parents=True)
      (self.root / d / "tile").write_text("old")
    assert sorted(mapd_manager.get_files_for_cleanup()) == [str(self.root / "db"), str(self.root / "v1.9.0")]
    mapd_manager.cleanup_old_osm_data(mapd_manager.get_files_for_cleanup())
    assert sorted(os.listdir(self.root)) == ["mapd", "offline"]

  def _update_db(self, **values):
    store = FakeParams(OsmDbUpdatesCheck=True, **values)
    mem = FakeParams()
    with mock.patch.object(mapd_manager, "params", store), mock.patch.object(mapd_manager, "mem_params", mem):
      mapd_manager.update_osm_db()
    return store.values, mem.values

  def test_update_db_state_only_in_the_us(self):
    # TOP (B-35): a state left from before a switch to another country (cleared at the settings' next refresh) was
    # downloaded with it, GBs
    store, mem = self._update_db(OsmLocationName="TW", OsmStateName="CA")
    assert mem["OSMDownloadLocations"] == {"nations": ["TW"], "states": []} and store["OsmDbUpdatesCheck"] is False
    _, mem = self._update_db(OsmLocationName="US", OsmStateName="CA")
    assert mem["OSMDownloadLocations"] == {"nations": [], "states": ["CA"]}
    _, mem = self._update_db(OsmLocationName="US", OsmStateName="All")
    assert mem["OSMDownloadLocations"] == {"nations": ["US"], "states": []}

  def test_update_db_without_a_country(self):
    # TOP (B-35): set to None after the download was asked: nothing asked for [None], no date of a download
    store, mem = self._update_db(OsmLocationName=None)
    assert store["OsmDbUpdatesCheck"] is False and "OsmDownloadedDate" not in store and "OSMDownloadLocations" not in mem

  def test_filter_all_any_case(self):
    # TOP (B-33): remove("All") raised on "all" outside the US
    assert mapd_manager.filter_nations_and_states(["TW"], ["all"]) == (["TW"], [])
    assert mapd_manager.filter_nations_and_states(["TW"], ["All"]) == (["TW"], [])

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
