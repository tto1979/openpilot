import json
import os
import shutil
import tempfile

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.comma import agnos
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

# the paths the updater and launch_chffrplus.sh pass in, both symlinks to openpilot/common/hardware/comma/agnos.json
MANIFESTS = [os.path.join(BASEDIR, "openpilot/system/hardware/comma/agnos.json"),
             os.path.join(BASEDIR, "system/hardware/tici/agnos.json")]
TICI_MANIFEST = os.path.join(BASEDIR, "openpilot/common/hardware/comma", agnos.TICI_MANIFEST_NAME)


def load(path: str) -> list[dict]:
  with open(path) as f:
    return json.load(f)


class TestAgnosTici(OpenpilotTestCase):
  def setup_method(self):
    self.tmp = tempfile.mkdtemp()

  def teardown_method(self):
    shutil.rmtree(self.tmp)

  def _manifest(self, manifest: list[dict], tici: bool = True) -> str:
    # a branch's manifest, with or without agnos_tici.json next to it
    path = os.path.join(self.tmp, "agnos.json")
    with open(path, "w") as f:
      json.dump(manifest, f)
    if tici:
      shutil.copy(TICI_MANIFEST, os.path.join(self.tmp, agnos.TICI_MANIFEST_NAME))
    return path

  @parameterized.expand([(m,) for m in MANIFESTS], names=("manifest",))
  def test_tici_overrides(self, manifest, mocker):
    tici = {p["name"]: p for p in load(TICI_MANIFEST)}
    stock = {p["name"]: p for p in load(manifest)}
    mocker.patch.object(agnos, "is_tici", return_value=True)
    update = {p["name"]: p for p in agnos.load_manifest(manifest)}

    assert list(update) == list(stock)
    for name, p in update.items():
      assert p == (tici[name] if name in agnos.TICI_PARTITIONS else stock[name])
    assert update["abl"]["hash_raw"] == agnos.TICI_ABL
    # the comma 3X/four take it as is
    mocker.patch.object(agnos, "is_tici", return_value=False)
    assert agnos.load_manifest(manifest) == load(manifest)

  def test_any_agnos_gets_the_tici_bootloader(self, mocker):
    # a newer AGNOS (as after an upstream merge) goes on a comma three too, with the tici abl/boot
    newer = [{**p, "hash_raw": "0" * 64} if p["name"] in ("xbl", "system") else p for p in load(MANIFESTS[0])]
    mocker.patch.object(agnos, "is_tici", return_value=True)
    update = {p["name"]: p["hash_raw"] for p in agnos.load_manifest(self._manifest(newer))}
    tici = {p["name"]: p["hash_raw"] for p in load(TICI_MANIFEST)}
    assert all(update[n] == tici[n] for n in agnos.TICI_PARTITIONS)
    assert update["system"] == update["xbl"] == "0" * 64

  def test_tici_agnos_as_it_is(self, mocker):
    # comma's own comma three AGNOS (12.8: release-tici, -c3 branches) carries the tici abl/boot already,
    # and those branches have no agnos_tici.json
    tici = {p["name"]: p for p in load(TICI_MANIFEST)}
    native = [tici.get(p["name"], p) for p in load(MANIFESTS[0])]
    mocker.patch.object(agnos, "is_tici", return_value=True)
    assert agnos.load_manifest(self._manifest(native, tici=False)) == native

  def test_tici_abl(self):
    assert {p["hash_raw"] for p in load(TICI_MANIFEST) if p["name"] == "abl"} == {agnos.TICI_ABL}
    assert agnos.TICI_ABL not in agnos.INCOMPATIBLE_TICI_ABL

  def test_refuses_incompatible_abl(self, mocker):
    stock = load(MANIFESTS[0])
    path = self._manifest(stock, tici=False)
    # a tici manifest that slipped in the stock abl (built for the comma 3X/four)
    with open(os.path.join(self.tmp, agnos.TICI_MANIFEST_NAME), "w") as f:
      json.dump([p for p in stock if p["name"] in agnos.TICI_PARTITIONS], f)
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaisesRegex(Exception, "would not boot a comma three"):
      agnos.load_manifest(path)

  def test_refuses_without_tici_manifest(self, mocker):
    # a branch without agnos_tici.json would put the comma 3X/four bootloader on a comma three
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaises(FileNotFoundError):
      agnos.load_manifest(self._manifest(load(MANIFESTS[0]), tici=False))
