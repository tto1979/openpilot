import json
import os
import tempfile

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.comma import agnos
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

# the paths the updater and launch_chffrplus.sh pass in, both symlinks to openpilot/common/hardware/comma/agnos.json
MANIFESTS = [os.path.join(BASEDIR, "openpilot/system/hardware/comma/agnos.json"),
             os.path.join(BASEDIR, "system/hardware/tici/agnos.json")]
TICI_MANIFEST = os.path.join(BASEDIR, "openpilot/common/hardware/comma", agnos.TICI_MANIFEST_NAME)


class TestAgnosTici(OpenpilotTestCase):
  @parameterized.expand([(m,) for m in MANIFESTS], names=("manifest",))
  def test_tici_overrides(self, manifest, mocker):
    with open(TICI_MANIFEST) as f:
      tici = {p["name"]: p for p in json.load(f)}

    is_tici = mocker.patch.object(agnos, "is_tici", return_value=False)
    stock = {p["name"]: p for p in agnos.load_manifest(manifest)}
    # as if this AGNOS had booted a comma three
    mocker.patch.object(agnos, "TICI_VALIDATED_SYSTEM", {**agnos.TICI_VALIDATED_SYSTEM, stock["system"]["hash_raw"]: "test"})
    is_tici.return_value = True
    update = {p["name"]: p for p in agnos.load_manifest(manifest)}

    assert list(update) == list(stock)
    for name, p in update.items():
      assert p == (tici[name] if name in agnos.TICI_PARTITIONS else stock[name])
    assert update["abl"]["hash_raw"] not in agnos.INCOMPATIBLE_TICI_ABL

  def test_refuses_incompatible_abl(self, mocker):
    with open(MANIFESTS[0]) as f:
      stock = json.load(f)
    with tempfile.TemporaryDirectory() as tmp:
      with open(os.path.join(tmp, "agnos.json"), "w") as f:
        json.dump(stock, f)
      # a tici manifest that slipped in the stock abl (built for the comma 3X/four)
      with open(os.path.join(tmp, agnos.TICI_MANIFEST_NAME), "w") as f:
        json.dump([p for p in stock if p["name"] in agnos.TICI_PARTITIONS], f)
      mocker.patch.object(agnos, "is_tici", return_value=True)
      systems = {p["hash_raw"]: "test" for p in stock if p["name"] == "system"}
      mocker.patch.object(agnos, "TICI_VALIDATED_SYSTEM", {**agnos.TICI_VALIDATED_SYSTEM, **systems})
      with self.assertRaisesRegex(Exception, "would not boot a comma three"):
        agnos.load_manifest(os.path.join(tmp, "agnos.json"))

  @parameterized.expand([(m,) for m in MANIFESTS], names=("manifest",))
  def test_refuses_unvalidated_system(self, manifest, mocker):
    # AGNOS 20.7 boot loops a comma three: this branch's manifest must not reach one
    with open(manifest) as f:
      system = next(p for p in json.load(f) if p["name"] == "system")
    assert system["hash_raw"] not in agnos.TICI_VALIDATED_SYSTEM
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with self.assertRaisesRegex(Exception, "hasn't been validated on a comma three"):
      agnos.load_manifest(manifest)
    # the comma 3X/four take it as is
    mocker.patch.object(agnos, "is_tici", return_value=False)
    assert agnos.load_manifest(manifest)

  @parameterized.expand([(m,) for m in MANIFESTS], names=("manifest",))
  def test_unvalidated_system_opt_in(self, manifest, mocker):
    # a comma three that's validating this AGNOS takes it, still with the tici bootloader and kernel
    mocker.patch.object(agnos, "is_tici", return_value=True)
    with tempfile.TemporaryDirectory() as tmp:
      flag = os.path.join(tmp, "tici_allow_unvalidated_agnos")
      mocker.patch.object(agnos, "TICI_ALLOW_UNVALIDATED", flag)
      with self.assertRaisesRegex(Exception, "hasn't been validated on a comma three"):
        agnos.load_manifest(manifest)
      open(flag, "w").close()
      update = {p["name"]: p for p in agnos.load_manifest(manifest)}
    with open(TICI_MANIFEST) as f:
      tici = {p["name"]: p for p in json.load(f)}
    for name in agnos.TICI_PARTITIONS:
      assert update[name]["hash_raw"] == tici[name]["hash_raw"]

  def test_takes_validated_system(self, mocker):
    # AGNOS 19.9's userspace, as main-0.11.2 flashes it on a comma three
    with open(MANIFESTS[0]) as f:
      stock = json.load(f)
    validated = next(h for h, v in agnos.TICI_VALIDATED_SYSTEM.items() if v == "19.9")
    with tempfile.TemporaryDirectory() as tmp:
      with open(os.path.join(tmp, "agnos.json"), "w") as f:
        json.dump([{**p, "hash_raw": validated} if p["name"] == "system" else p for p in stock], f)
      with open(TICI_MANIFEST) as src, open(os.path.join(tmp, agnos.TICI_MANIFEST_NAME), "w") as dst:
        dst.write(src.read())
      mocker.patch.object(agnos, "is_tici", return_value=True)
      update = {p["name"]: p for p in agnos.load_manifest(os.path.join(tmp, "agnos.json"))}
    assert update["system"]["hash_raw"] == validated
    assert {update[n]["hash_raw"] for n in agnos.TICI_PARTITIONS}.isdisjoint({p["hash_raw"] for p in stock if p["name"] in agnos.TICI_PARTITIONS})
