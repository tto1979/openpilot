import json
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from pathlib import Path

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.params import Params
from openpilot.system.athena import registration
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID
from openpilot.system.athena.tests.helpers import MockResponse
from openpilot.common.hardware.hw import Paths


class TestRegistration(OpenpilotTestCase):

  def setup_method(self):
    # clear params and setup key paths
    self.params = Params()

    persist_dir = Path(Paths.persist_root()) / "comma"
    persist_dir.mkdir(parents=True, exist_ok=True)

    self.priv_key = persist_dir / "id_rsa"
    self.pub_key = persist_dir / "id_rsa.pub"
    self.dongle_id = persist_dir / "dongle_id"

  def _generate_keys(self):
    k = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    with open(self.priv_key, "wb") as f:
      f.write(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.TraditionalOpenSSL, serialization.NoEncryption()))
    with open(self.pub_key, "wb") as f:
      f.write(k.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))

  def test_valid_cache(self, mocker):
    # if all params are written, return the cached dongle id.
    # should work with a dongle ID on either /persist/ or normal params
    self._generate_keys()

    dongle = "DONGLE_ID_123"
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    for persist, params in [(True, True), (True, False), (False, True)]:
      self.params.put("DongleId", dongle if params else "", block=True)
      with open(self.dongle_id, "w") as f:
        f.write(dongle if persist else "")
      assert register() == dongle
      assert not m.called

  def test_no_keys(self, mocker):
    # missing pubkey
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    dongle = register()
    assert m.call_count == 0
    assert dongle == UNREGISTERED_DONGLE_ID
    assert self.params.get("DongleId") == dongle

  def test_missing_cache(self, mocker):
    # keys exist but no dongle id
    self._generate_keys()
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    dongle = "DONGLE_ID_123"
    m.return_value = MockResponse(json.dumps({'dongle_id': dongle}), 200)
    assert register() == dongle
    assert m.call_count == 1

    # call again, shouldn't hit the API this time
    assert register() == dongle
    assert m.call_count == 1
    assert self.params.get("DongleId") == dongle

  def test_unregistered(self, mocker):
    # keys exist, but unregistered
    self._generate_keys()
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    m.return_value = MockResponse(None, 402)
    dongle = register()
    assert m.call_count == 1
    assert dongle == UNREGISTERED_DONGLE_ID
    assert self.params.get("DongleId") == dongle

  def test_no_internet(self, mocker):
    # TOP: it gives up in time, with a spinner or not, and the next starts wait less until it registers. They waited a minute each
    self._generate_keys()
    clock = [0.]

    def no_answer(*args, timeout, **kwargs):
      clock[0] += timeout
      raise ConnectionError
    mocker.patch.object(registration, "time", mocker.Mock(monotonic=lambda: clock[0], sleep=lambda s: clock.__setitem__(0, clock[0] + s)))
    spinner = mocker.patch("openpilot.system.athena.registration.Spinner")
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True, side_effect=no_answer)
    for device in ("tizi", "tici"):
      mocker.patch.object(registration, "PC", False)
      hw = mocker.patch.object(registration, "HARDWARE")
      hw.get_device_type.return_value, hw.get_imei.return_value, hw.get_serial.return_value = device, "123", "s"
      for show_spinner, limit in ((True, registration.API_TIMEOUT), (False, registration.RETRY_API_TIMEOUT), (True, registration.RETRY_API_TIMEOUT)):
        clock[0] = 0.
        assert register(show_spinner) == UNREGISTERED_DONGLE_ID
        assert limit < clock[0] < limit + 20., (device, show_spinner)
        assert self.params.get("DongleId") is None and self.params.get_bool(registration.GAVE_UP)
      assert spinner.return_value.close.called
      # with internet: registered, and what was given up forgotten
      m.side_effect, m.return_value = None, MockResponse(json.dumps({'dongle_id': "DONGLE_ID_123"}), 200)
      assert register() == "DONGLE_ID_123" == self.params.get("DongleId") and not self.params.get_bool(registration.GAVE_UP)
      m.side_effect = no_answer
      self.params.remove("DongleId")

  def test_a_first_start_without_internet_waits(self, mocker):
    self._generate_keys()
    mocker.patch.object(registration, "time", mocker.Mock(monotonic=mocker.Mock(side_effect=[0., 5., 30., 59.]), sleep=mocker.Mock()))
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    m.side_effect = [ConnectionError, MockResponse(json.dumps({'dongle_id': "DONGLE_ID_123"}), 200)]
    assert register() == "DONGLE_ID_123" and m.call_count == 2
