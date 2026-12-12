"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
import shutil
import tempfile
from typing import cast

from openpilot.common.params import Params

from openpilot.top import get_file_hash
from openpilot.top.mapd import MAPD_PATH
from openpilot.top.mapd.mapd_installer import MAPD_SHA256, VERSION, update_installed_version
from openpilot.top.mapd.update_version import MAPD_HASH_PATH
from openpilot.common.test import OpenpilotTestCase


class FakeParams:
  def __init__(self):
    self.values = {"MapdVersion": "old"}

  def put(self, key, value):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class TestMapdVersion(OpenpilotTestCase):
  def test_compare_versions(self):
    mapd_hash = get_file_hash(MAPD_PATH)

    with open(MAPD_HASH_PATH) as f:
      current_hash = f.read().strip()

    assert current_hash == mapd_hash, "Run top/mapd/update_version.py to update the current mapd version and hash"
    assert MAPD_SHA256 == mapd_hash, "Run top/mapd/update_version.py to update the current mapd version and hash"

  def test_version_only_for_the_bundled_mapd(self):
    # TOP (M22): MapdVersion only once the binary is there, runs and is the one TOP ships
    params = FakeParams()
    assert update_installed_version(VERSION, cast(Params, params))
    assert params.values["MapdVersion"] == VERSION
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "mapd")
      for setup in ("missing", "not executable", "other binary"):
        if setup == "not executable":
          shutil.copy(MAPD_PATH, path)
          os.chmod(path, 0o644)
        elif setup == "other binary":
          with open(path, "wb") as f:
            f.write(b"not mapd")
          os.chmod(path, 0o755)
        params = FakeParams()
        assert not update_installed_version(VERSION, cast(Params, params), path), setup
        assert "MapdVersion" not in params.values, setup
