"""TOP: SSH with a phone's own key (opview_api/ssh.py), allowed on the device's screen, and /api/home's offroad mode"""
import base64
import hashlib
import hmac
import os
import tempfile
import time
from types import SimpleNamespace
from typing import Any, cast
from unittest import mock

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings import top
from openpilot.selfdrive.ui.layouts.settings.top_common import PhoneSsh
from openpilot.selfdrive.ui.mici.layouts.settings import top as mici_top
from openpilot.selfdrive.ui.widgets.ssh_key import SshKeyFetcher
from openpilot.system.ui.widgets import DialogResult
from openpilot.top.system.opview_api import home, ssh
from openpilot.top.system.opview_api.errors import ApiError
from openpilot.top.system.opview_api.pairing import device_key

GITHUB = "ssh-rsa AAAAB3NzaC1yc2E tim@pc"


def make_key(n: int) -> str:
  blob = (11).to_bytes(4, "big") + b"ssh-ed25519" + (32).to_bytes(4, "big") + bytes([n]) * 32
  return "ssh-ed25519 " + base64.b64encode(blob).decode()


class TestPhoneSsh(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put_bool("IsOffroad", True, block=True)
    self.api = ssh.SshAPI(self.params)

  def _refused(self, code: str, action, body: dict) -> None:
    with self.assertRaises(ApiError) as e:
      action(body)
    assert e.exception.code == code

  def test_only_keys(self):
    key = make_key(1)
    assert ssh.parse_key(key) == ssh.parse_key(f"  {key}   some comment \n") == key
    blob = base64.b64decode(key.split()[1])
    # nothing that could be another line, an option or a command in sshd's list
    for bad in (None, 5, {}, "", "ssh-ed25519", GITHUB, "x" * 5000, key.replace("ssh-ed25519", "ssh-rsa"), 'command="reboot" ' + key,
                "ssh-ed25519 " + base64.b64encode(blob[:-1]).decode(), "ssh-ed25519 " + base64.b64encode(blob + b"x").decode(),
                "ssh-ed25519 " + base64.b64encode(b"x" * len(blob)).decode(), "ssh-ed25519 !!!!"):
      assert ssh.parse_key(bad) is None, bad
      self._refused("ssh_key", self.api.request, {"key": bad})
    assert ssh.clean_name("Tim's <b>Pixel</b>\n 8 \t Pro\x00") == "Tims bPixelb 8 Pro"
    assert ssh.clean_name("手機") == "手機" and ssh.clean_name(None) == "" and len(ssh.clean_name("a" * 99)) == ssh.NAME_CHARS

  def test_allowed_on_the_device_only(self):
    key, other = make_key(1), make_key(2)
    self.params.put(ssh.KEYS_PARAM, GITHUB, block=True)  # as GitHub's are kept: no newline at the end
    assert self.api.key({"key": key})["state"] == "none"
    answer = self.api.request({"key": key + " comment", "name": "Pixel 8\nssh-rsa AAAA"})
    assert (answer["state"], answer["enabled"]) == ("waiting", False)
    assert answer["code"] == ssh.check_code(key) != ssh.check_code(other)
    assert len(answer["code"]) == 14
    # asking changes nothing, however often
    assert self.api.request({"key": key})["state"] == "waiting"
    assert self.params.get(ssh.KEYS_PARAM) == GITHUB and not self.params.get_bool("SshEnabled")
    # another's doesn't take its place on the screen
    self._refused("ssh_busy", self.api.request, {"key": other})
    request = ssh.pending(self.params)
    assert request is not None and request["key"] == key

    ssh.allow(self.params, key, "Pixel 8")
    assert str(self.params.get(ssh.KEYS_PARAM)).splitlines() == [GITHUB, f"{key} topview Pixel 8"]
    assert self.params.get_bool("SshEnabled") and ssh.pending(self.params) is None
    assert self.api.request({"key": key})["state"] == "allowed" and ssh.pending(self.params) is None
    ssh.allow(self.params, key, "again")
    assert len(ssh.phone_keys(self.params)) == 1

    # a phone forgets its own only
    ssh.allow(self.params, other, "")
    assert self.api.forget({"key": key})["state"] == "none"
    assert str(self.params.get(ssh.KEYS_PARAM)).splitlines() == [GITHUB, f"{other} topview"]
    ssh.remove_phone_keys(self.params)
    assert str(self.params.get(ssh.KEYS_PARAM)).splitlines() == [GITHUB]

  def test_request_ends(self):
    self.api.request({"key": make_key(1)})
    for ahead, there in ((ssh.REQUEST_VALID_S - 5, True), (ssh.REQUEST_VALID_S + 1, False), (-5, False)):
      with mock.patch.object(ssh.time, "monotonic", return_value=time.monotonic() + ahead):
        assert (ssh.pending(self.params) is not None) == there, ahead
    for bad in ({}, {"key": make_key(1)}, {"key": "x", "time": time.monotonic()}, [1]):
      self.params.put(ssh.REQUEST_PARAM, bad, block=True)
      assert ssh.pending(self.params) is None, bad
    self.params.put_bool("IsOffroad", False, block=True)
    self._refused("onroad", self.api.request, {"key": make_key(1)})
    # taken back
    self.params.put_bool("IsOffroad", True, block=True)
    self.api.request({"key": make_key(1)})
    assert self.api.forget({"key": make_key(1)})["state"] == "none" and ssh.pending(self.params) is None

  def test_host_key_is_the_devices(self):
    with tempfile.TemporaryDirectory() as d, mock.patch.object(ssh, "HOST_KEY_PATH", os.path.join(d, "key.pub")):
      assert not self.api.status()["ready"]
      self._refused("ssh_off", self.api.host, {"nonce": "a" * 32})
      with open(ssh.HOST_KEY_PATH, "w") as f:
        f.write(make_key(7) + " root@comma\n")
      assert self.api.status()["ready"]
      for bad in (None, "", "a" * 31, "A" * 32, 5):
        self._refused("nonce", self.api.host, {"nonce": bad})
      answer = self.api.host({"nonce": "ab" * 16})
      assert answer["host_key"] == make_key(7)
      expected = hmac.new(bytes.fromhex(device_key(self.params)), f"opview ssh {'ab' * 16} {make_key(7)}".encode(), hashlib.sha256).hexdigest()
      assert answer["proof"] == expected

  def test_github_keys_leave_the_phones(self):
    ssh.allow(self.params, make_key(1), "Pixel 8")
    fetcher = SshKeyFetcher(self.params)
    with mock.patch("openpilot.selfdrive.ui.widgets.ssh_key.requests.get", return_value=mock.Mock(text=GITHUB + "\n")):
      fetcher._fetch_thread("tim")
    assert str(self.params.get(ssh.KEYS_PARAM)).splitlines() == [GITHUB, f"{make_key(1)} topview Pixel 8"]
    fetcher.clear()  # REMOVE: nobody's left
    assert not self.params.get(ssh.KEYS_PARAM)

  def test_screens(self):
    phone = PhoneSsh(self.params)
    phone.update(0.)
    assert not phone.shown
    self.api.request({"key": make_key(1), "name": "Pixel 8"})
    phone.update(0.5)
    assert not phone.shown  # once a second
    phone.update(1.5)
    assert phone.shown and phone.code == ssh.check_code(make_key(1)) and phone.code in phone.description() and "Pixel 8" in phone.description()

    page = cast(Any, SimpleNamespace(_phone_ssh=phone))
    offroad = SimpleNamespace(is_offroad=lambda: self.params.get_bool("IsOffroad"))
    with mock.patch.multiple(top, gui_app=mock.DEFAULT, ConfirmDialog=mock.DEFAULT, ui_state=offroad) as mocks:
      top.TopLayout._phone_ssh_prompt(page)
      (text, _), callback = mocks["ConfirmDialog"].call_args.args, mocks["ConfirmDialog"].call_args.kwargs["callback"]
      assert phone.code in text and "Pixel 8" in text
      callback(DialogResult.CANCEL)
      self.params.put_bool("IsOffroad", False, block=True)
      callback(DialogResult.CONFIRM)
      assert not ssh.phone_keys(self.params)
      self.params.put_bool("IsOffroad", True, block=True)
      # the key that was shown, whatever was asked for since
      self.params.remove(ssh.REQUEST_PARAM)
      self.api.request({"key": make_key(2), "name": "other"})
      callback(DialogResult.CONFIRM)
      assert ssh.phone_keys(self.params) == [f"{make_key(1)} topview Pixel 8"]
    phone.update(9.)
    assert phone.shown and phone.request is None and "Pixel 8" in phone.description()
    with mock.patch.multiple(mici_top, gui_app=mock.DEFAULT, BigConfirmationDialog=mock.DEFAULT, ui_state=offroad) as mocks:
      mici_top.TopLayoutMici._phone_ssh_prompt(page)
      assert mocks["BigConfirmationDialog"].call_args.kwargs["red"] is True
      mocks["BigConfirmationDialog"].call_args.args[2]()
    phone.update(99.)
    assert not phone.shown and not ssh.phone_keys(self.params)
    self.api.request({"key": make_key(3), "name": "C4"})
    phone.update(999.)
    with mock.patch.multiple(mici_top, gui_app=mock.DEFAULT, BigConfirmationDialog=mock.DEFAULT, ui_state=offroad) as mocks:
      mici_top.TopLayoutMici._phone_ssh_prompt(page)
      assert phone.code in mocks["BigConfirmationDialog"].call_args.args[0]
      mocks["BigConfirmationDialog"].call_args.args[2]()
    assert ssh.phone_keys(self.params) == [f"{make_key(3)} topview C4"]


class TestOffroadMode(OpenpilotTestCase):
  def test_not_while_steering(self):
    params, steers = Params(), mock.Mock(return_value=True)
    api = home.HomeAPI(params)
    assert api.status() == {"offroad": False, "offroad_mode": False, "car_model": "", "car": ""}
    params.put("CarModel", "TOYOTA_PRIUS_V", block=True)
    assert api.status()["car_model"] == "TOYOTA_PRIUS_V"
    with mock.patch.object(home, "openpilot_steers", steers):
      with self.assertRaises(ApiError) as e:
        api.offroad_mode({"enabled": True})
      assert e.exception.code == "engaged" and not params.get_bool(home.OFFROAD_MODE)
      steers.return_value = False
      assert api.offroad_mode({"enabled": True})["offroad_mode"] and params.get_bool(home.OFFROAD_MODE)
      # offroad there's nothing to ask, nor for the way back
      steers.side_effect = AssertionError
      params.put_bool("IsOffroad", True, block=True)
      assert api.offroad_mode({"enabled": True})["offroad_mode"]
      params.put_bool("IsOffroad", False, block=True)
      assert not api.offroad_mode({"enabled": False})["offroad_mode"]
    for bad in (None, 1, "true"):
      with self.assertRaises(ApiError):
        api.offroad_mode({"enabled": bad})

  def test_steers(self):
    def answer(engaged, alka):
      states = {}
      if engaged is not None:
        states["selfdriveState"] = messaging.new_message("selfdriveState")
        states["selfdriveState"].selfdriveState.enabled = engaged
      if alka is not None:
        states["topControlsState"] = messaging.new_message("topControlsState")
        states["topControlsState"].topControlsState.alkaActive = alka
      return mock.patch.multiple(home.messaging, sub_sock=lambda name, **_: name, recv_one=states.get)
    for engaged, alka, steers in ((None, None, False), (False, None, False), (False, False, False), (True, None, True), (False, True, True),
                                  (None, True, True)):
      with answer(engaged, alka):
        assert home.openpilot_steers() == steers, (engaged, alka)
