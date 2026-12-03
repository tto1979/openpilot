from openpilot.common.test import OpenpilotTestCase
from openpilot.common.hardware.comma import modem
from openpilot.common.hardware.comma.modem import Modem, State


class FakeModem(Modem):
  """the AT channel of an EG25 whose "usbnet" is set to `usbnet`"""

  def __init__(self, usbnet: str | None):
    super().__init__()
    self.usbnet = usbnet
    self.sent: list[str] = []

  def _at(self, cmd):
    self.sent.append(cmd)
    if cmd == 'AT+QCFG="usbnet"':
      return [] if self.usbnet is None else [f'+QCFG: "usbnet",{self.usbnet}']
    if cmd.startswith('AT+QCFG="usbnet",'):
      self.usbnet = cmd.split(",")[-1]
    return []

  def changes(self) -> list[str]:
    return [c for c in self.sent if c != 'AT+QCFG="usbnet"']


class TestModemUsbnet(OpenpilotTestCase):
  """TOP: AGNOS 20 leaves a comma three's EG25 in ECM mode, this branch puts it back in QMI mode"""

  def _env(self, mocker, tici: bool):
    mocker.patch.object(modem.os, "environ", {"TICI_HW": "1"} if tici else {})

  def test_ecm_goes_back_to_qmi(self, mocker):
    self._env(mocker, tici=True)
    m = FakeModem("1")
    assert not m._ensure_qmi_usbnet()
    assert m.changes() == ['AT+QCFG="usbnet",0', 'AT+QCFG="qcautoconnect",0', "AT+CFUN=1,1"]
    assert m.usbnet == "0"

  def test_qmi_is_left_alone(self, mocker):
    self._env(mocker, tici=True)
    m = FakeModem("0")
    assert m._ensure_qmi_usbnet()
    assert m.changes() == []

  def test_tried_once(self, mocker):
    # a modem that doesn't take it isn't reset on every pass
    self._env(mocker, tici=True)
    m = FakeModem("1")
    m._at = lambda cmd: (m.sent.append(cmd), ['+QCFG: "usbnet",1'] if cmd == 'AT+QCFG="usbnet"' else [])[1]
    assert not m._ensure_qmi_usbnet()
    sent = len(m.sent)
    assert m._ensure_qmi_usbnet()
    assert len(m.sent) == sent

  def test_unknown_or_not_tici(self, mocker):
    self._env(mocker, tici=True)
    m = FakeModem(None)  # no answer: not ready, or a modem without it
    assert m._ensure_qmi_usbnet()
    assert m.changes() == []
    self._env(mocker, tici=False)
    m = FakeModem("1")  # the comma 3X/four: not ours to change
    assert m._ensure_qmi_usbnet()
    assert m.sent == []

  def test_before_the_identity_read(self, mocker):
    # without a SIM the identity read never finishes, so the switch has to come first
    self._env(mocker, tici=True)
    mocker.patch.object(modem.os.path, "exists", return_value=True)
    mocker.patch.object(modem.subprocess, "run")
    m = FakeModem("1")
    mocker.patch.object(m, "_init_at_channel", return_value=True)
    read_identity = mocker.patch.object(m, "_read_identity")
    assert m._do_initializing() == State.INITIALIZING
    read_identity.assert_not_called()
    assert "AT+CFUN=1,1" in m.sent
