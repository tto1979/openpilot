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
      with self.assertRaisesRegex(Exception, "would not boot a comma three"):
        agnos.load_manifest(os.path.join(tmp, "agnos.json"))
