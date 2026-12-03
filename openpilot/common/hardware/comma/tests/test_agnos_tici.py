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


def with_hashes(manifest: list[dict], hashes: dict[str, str]) -> list[dict]:
  return [{**p, "hash_raw": hashes[p["name"]]} if p["name"] in hashes else p for p in manifest]


class TestAgnosTici(OpenpilotTestCase):
  def setup_method(self):
    self.tmp = tempfile.mkdtemp()

  def teardown_method(self):
    shutil.rmtree(self.tmp)

  def _newer(self) -> list[dict]:
    # this branch's manifest with a system image no comma three has booted
    return [{**p, "hash_raw": "0" * 64} if p["name"] == "system" else p for p in load(MANIFESTS[0])]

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
    flashed = {n: (tici[n] if n in agnos.TICI_PARTITIONS else p)["hash_raw"] for n, p in stock.items()}
    # as if this AGNOS had booted a comma three
    mocker.patch.object(agnos, "TICI_VALIDATED", {**agnos.TICI_VALIDATED, "test": flashed})
    mocker.patch.object(agnos, "is_tici", return_value=True)
    update = {p["name"]: p for p in agnos.load_manifest(manifest)}

    assert list(update) == list(stock)
    for name, p in update.items():
      assert p == (tici[name] if name in agnos.TICI_PARTITIONS else stock[name])
    assert update["abl"]["hash_raw"] not in agnos.INCOMPATIBLE_TICI_ABL

  def test_refuses_incompatible_abl(self, mocker):
    stock = load(MANIFESTS[0])
    path = self._manifest(stock, tici=False)
    # a tici manifest that slipped in the stock abl (built for the comma 3X/four)
    with open(os.path.join(self.tmp, agnos.TICI_MANIFEST_NAME), "w") as f:
      json.dump([p for p in stock if p["name"] in agnos.TICI_PARTITIONS], f)
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaisesRegex(Exception, "would not boot a comma three"):
      agnos.load_manifest(path)

  @parameterized.expand([(m,) for m in MANIFESTS], names=("manifest",))
  def test_own_agnos_is_validated(self, manifest, mocker):
    # this branch's AGNOS 20.7, as it's flashed on a comma three: the setup screen's installer has to boot it
    mocker.patch.object(agnos, "is_tici", return_value=True)
    assert agnos.tici_validated(agnos.load_manifest(manifest)) == "20.7 (main-0.11.3-dev)"

  def test_refuses_unvalidated_agnos(self, mocker):
    # an AGNOS that hasn't booted a comma three (the next one this branch moves to)
    newer = self._newer()
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaisesRegex(Exception, "hasn't been validated on a comma three"):
      agnos.load_manifest(self._manifest(newer))
    # the comma 3X/four take it as is
    mocker.patch.object(agnos, "is_tici", return_value=False)
    assert agnos.load_manifest(self._manifest(newer)) == newer

  @parameterized.expand([(v,) for v in agnos.TICI_VALIDATED], names=("version",))
  def test_takes_validated_agnos(self, version, mocker):
    # each comma three AGNOS, as its branch ships it: the stock abl/boot that agnos_tici.json replaces,
    # or comma's own comma three image (12.8) as it is
    parts = agnos.TICI_VALIDATED[version]
    tici = {p["name"]: p["hash_raw"] for p in load(TICI_MANIFEST)}
    native = all(parts[n] == tici[n] for n in agnos.TICI_PARTITIONS) and version.startswith("12.8")
    stock = load(MANIFESTS[0])
    shipped = with_hashes(stock, parts if native else {n: h for n, h in parts.items() if n not in agnos.TICI_PARTITIONS})
    mocker.patch.object(agnos, "is_tici", return_value=True)
    update = agnos.load_manifest(self._manifest(shipped, tici=not native))
    assert agnos.tici_validated(update) == version
    assert {p["name"]: p["hash_raw"] for p in update} == parts

  def test_refuses_a_partial_match(self, mocker):
    # AGNOS 19.9's userspace with a new XBL (20.7 brought one): every partition has to match, not only system
    parts = {n: h for n, h in agnos.TICI_VALIDATED["19.9 (main-0.11.2)"].items() if n not in agnos.TICI_PARTITIONS}
    parts["xbl"] = "f" * 64
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaisesRegex(Exception, "hasn't been validated on a comma three"):
      agnos.load_manifest(self._manifest(with_hashes(load(MANIFESTS[0]), parts)))

  def test_refuses_without_tici_manifest(self, mocker):
    # a branch without agnos_tici.json would put the comma 3X/four bootloader on a comma three
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaises(FileNotFoundError):
      agnos.load_manifest(self._manifest(load(MANIFESTS[0]), tici=False))

  def test_unvalidated_opt_in(self, mocker):
    # a comma three that's validating a new AGNOS takes it, still with the tici bootloader and kernel
    mocker.patch.object(agnos, "is_tici", return_value=True)
    flag = os.path.join(self.tmp, "tici_allow_unvalidated_agnos")
    mocker.patch.object(agnos, "TICI_ALLOW_UNVALIDATED", flag)
    path = self._manifest(self._newer())
    with self.assertRaisesRegex(Exception, "hasn't been validated on a comma three"):
      agnos.load_manifest(path)
    open(flag, "w").close()
    update = {p["name"]: p for p in agnos.load_manifest(path)}
    tici = {p["name"]: p for p in load(TICI_MANIFEST)}
    for name in agnos.TICI_PARTITIONS:
      assert update[name]["hash_raw"] == tici[name]["hash_raw"]

  def test_check(self, mocker):
    # launch_chffrplus.sh sends a comma three back to AGNOS setup on CHECK_REFUSED, and only on it: a crash exits 1
    logger = mocker.MagicMock()
    mocker.patch.object(agnos, "is_tici", return_value=True)
    for manifest in MANIFESTS:
      assert agnos.check(manifest, logger) == 0
    assert agnos.check(self._manifest(self._newer()), logger) == agnos.CHECK_REFUSED != 1
    logger.exception.assert_called_once()
    mocker.patch.object(agnos, "is_tici", return_value=False)
    assert agnos.check(self._manifest(self._newer()), logger) == 0
