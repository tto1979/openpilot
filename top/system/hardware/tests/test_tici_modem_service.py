import subprocess
import tempfile
from pathlib import Path

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.system.hardware import tici_modem_service as svc

# AGNOS 20.7's /usr/comma/modem.py as it is (commaai/agnos-builder 2bcc5c4), what the service runs on the device
AGNOS_20_7 = str(Path(__file__).parent / "agnos_20.7_modem.py.txt")
IP = "10.20.30.40"
DNS = ["168.95.1.1", "168.95.192.1"]
# what AGNOS's own service would leave on a comma three
NEVER = ('AT+QCFG="usbnet",1', 'AT+QCFG="qcautoconnect",1', "AT+QSIMDET=1,0", "AT+QSIMSTAT=1", "AT+QSCLK=1")


def settings(sent: list[str]) -> list[str]:
  """the modem settings changed, and resets"""
  return [c for c in sent if c.startswith(("AT+QCFG=", "AT+QSIMDET=", "AT+QSIMSTAT=", "AT+QSCLK=", "AT+CFUN=")) and "," in c]


class FakeEG25:
  """A comma three's EG25 behind its AT port. With SIM detection on, the SIM reads as removed"""

  def __init__(self, usbnet: str = "0", autoconnect: str = "0", simdet: str = "0,0", takes_it: bool = True):
    self.cfg = {'"usbnet"': usbnet, '"qcautoconnect"': autoconnect, '"roamservice"': "1"}
    self.simdet = simdet
    self.takes_it = takes_it
    self.port = True  # the AT port, gone while the modem resets
    self.call = False
    self.sent: list[str] = []
    self.resets = 0

  def sim(self) -> bool:
    return self.simdet.split(",")[0] == "0"

  def __call__(self, cmd: str) -> list[str]:
    self.sent.append(cmd)
    if cmd.startswith("AT+QCFG="):
      key, _, value = cmd.removeprefix("AT+QCFG=").partition(",")
      if not value:
        return [f"+QCFG: {key},{self.cfg[key]}"]
      if self.takes_it:
        self.cfg[key] = value
      return []
    if cmd == "AT+QSIMDET?":
      return [f"+QSIMDET: {self.simdet}"]
    if cmd.startswith("AT+QSIMDET=") and self.takes_it:
      self.simdet = cmd.removeprefix("AT+QSIMDET=")
    if cmd == "AT+CFUN=1,1":
      self.resets += 1
      self.port = self.call = False
    answers = {
      "AT+CGMI": ["Quectel"], "AT+CGSN": ["867698046196591"], "AT+GMR": ["EG25GGBR07A08M2G"],
      "AT+QCCID": ["+QCCID: 89886920042507123456"] if self.sim() else [],
      "AT+CIMI": ["466920123456789"] if self.sim() else [],
      "AT+CGDCONT?": ['+CGDCONT: 1,"IP","","0.0.0.0",0,0'],
      "AT$QCRMCALL?": ["$QCRMCALL: 1,V4"] if self.call else [],
      "AT+CGPADDR=1": [f'+CGPADDR: 1,"{IP if self.call else "0.0.0.0"}"'],
      "AT+CGCONTRDP=1": [f'+CGCONTRDP: 1,5,"internet","{IP}.255.255.255.0","10.20.30.1","{DNS[0]}","{DNS[1]}"'],
    }
    if cmd == svc.DIAL:
      self.call = self.sim()
      return ["$QCRMCALL: 1,V4"] if self.call else []
    return answers.get(cmd, [])


class TestTiciModemService(OpenpilotTestCase):
  """TOP: on a comma three, AGNOS 20's modem service runs with QMI data and no SIM detection"""

  def setup_method(self):
    self.t = 1000.
    self.cmds: list[list[str]] = []

  def _run(self, cmd, **kw):
    self.cmds.append(cmd[1:] if cmd[0] == "sudo" else cmd)
    rc = 1 if cmd[1:4] == ["ip", "rule", "del"] else 0  # until there are none
    return subprocess.CompletedProcess(cmd, rc, "", "")

  def _modem(self, mocker, eg25: FakeEG25):
    agnos = svc.load_agnos_modem(AGNOS_20_7)
    m = svc.make_modem(agnos)()
    mocker.patch.object(m, "_at", side_effect=eg25)
    mocker.patch.object(m, "_sync_ports", return_value=True)
    mocker.patch.object(m, "_publish_state")
    mocker.patch.object(m, "_read_param", return_value="")
    mocker.patch.object(svc.subprocess, "run", side_effect=self._run)
    mocker.patch.object(svc.time, "sleep")
    mocker.patch.object(svc.time, "monotonic", side_effect=lambda: self.t)
    paths = {agnos.AT_PORT: lambda: eg25.port, "/sys/class/net/wwan0": lambda: True, "/sys/class/net/wwan0/qmi/raw_ip": lambda: True}
    mocker.patch.object(svc.os.path, "exists", side_effect=lambda p: paths[p]() if p in paths else False)
    return agnos, m

  def test_runs_on_agnos_20_7(self):
    with open(AGNOS_20_7) as f:
      assert svc.check_agnos_modem(f.read()) == []

  def test_refuses_what_it_doesnt_replace(self):
    with open(AGNOS_20_7) as f:
      src = f.read()
    assert svc.check_agnos_modem(src + "\ndef ecm(m):\n  m._at('AT+QCFG=\"usbnet\",1')\n") == ["ecm sets 'AT+QCFG=\"usbnet\",1'"]
    assert svc.check_agnos_modem(src + "\nclass Later:\n  def f(self):\n    return EcmSession()\n") == ["Later.f makes an EcmSession"]
    assert svc.check_agnos_modem(src.replace("def _poll_iface", "def _poll_iface_v2")) == ["no Modem._poll_iface"]
    assert svc.check_agnos_modem(src.replace("DIAL_CID = 1", "DIAL_ID = 1")) == ["no DIAL_CID"]
    assert svc.check_agnos_modem("class Modem(:") != []

  def test_idles_rather_than_run_it(self, mocker):
    idle = mocker.patch.object(svc, "_idle", side_effect=SystemExit)
    load = mocker.patch.object(svc, "load_agnos_modem")
    with tempfile.NamedTemporaryFile("w", suffix=".py") as bad:
      bad.write("class Modem:\n  pass\n")
      bad.flush()
      try:
        svc.main(bad.name)
      except SystemExit:
        pass
    assert idle.call_args[0][1][0] == "no Modem.__init__"
    load.assert_not_called()

  def test_undoes_agnos_and_connects(self, mocker):
    # what AGNOS 20.7's own service left: ECM, auto-connect and SIM detection, so no SIM
    eg25 = FakeEG25(usbnet="1", autoconnect="1", simdet="1,0")
    agnos, m = self._modem(mocker, eg25)
    assert m._initialize() == agnos.State.INITIALIZING
    assert settings(eg25.sent) == ['AT+QCFG="usbnet",0', 'AT+QCFG="qcautoconnect",0', "AT+QSIMDET=0,0", "AT+CFUN=1,1"]
    eg25.port = True  # back after the reset
    assert m._initialize() == agnos.State.CONNECTED
    assert settings(eg25.sent)[4:] == []  # nothing more to set
    assert m.S["iccid"] == "89886920042507123456"
    assert ["tee", "/sys/class/net/wwan0/qmi/raw_ip"] in self.cmds  # raw IP, as on main-0.11.2
    assert not [c for c in eg25.sent if c in NEVER]

  def test_sim_detection_alone(self, mocker):
    eg25 = FakeEG25(simdet="1,1")
    agnos, m = self._modem(mocker, eg25)
    assert m._initialize() == agnos.State.INITIALIZING
    assert "AT+QSIMDET=0,1" in eg25.sent and eg25.resets == 1
    assert 'AT+QCFG="usbnet",0' not in eg25.sent
    eg25.port = True
    assert m._initialize() == agnos.State.CONNECTED

  def test_clean_modem_isnt_reset(self, mocker):
    eg25 = FakeEG25()
    agnos, m = self._modem(mocker, eg25)
    assert m._initialize() == agnos.State.CONNECTED
    assert eg25.resets == 0
    assert not [c for c in eg25.sent if c in NEVER]

  def test_undone_once(self, mocker):
    # a modem that doesn't take it isn't reset on every pass
    eg25 = FakeEG25(usbnet="1", simdet="1,0", takes_it=False)
    agnos, m = self._modem(mocker, eg25)
    assert m._initialize() == agnos.State.INITIALIZING
    eg25.port = True
    assert m._initialize() == agnos.State.INITIALIZING
    assert eg25.resets == 1

  def test_data_call(self, mocker):
    eg25 = FakeEG25()
    agnos, m = self._modem(mocker, eg25)
    assert m._initialize() == agnos.State.CONNECTED
    assert m._poll_iface() == {"connected": False, "ip_address": ""}  # dials
    assert eg25.sent.count(svc.DIAL) == 1
    self.cmds.clear()
    assert m._poll_iface() == {"connected": True, "ip_address": IP}
    assert ["ip", "addr", "add", f"{IP}/32", "dev", "wwan0"] in self.cmds
    assert ["ip", "route", "replace", "default", "dev", "wwan0", "metric", "1000"] in self.cmds
    assert ["ip", "rule", "add", "from", IP, "table", "1000"] in self.cmds
    assert ["resolvectl", "dns", "wwan0", *DNS] in self.cmds
    self.cmds.clear()
    assert m._poll_iface() == {"connected": True, "ip_address": IP}
    assert self.cmds == []  # set up once

  def test_call_drops(self, mocker):
    eg25 = FakeEG25()
    _, m = self._modem(mocker, eg25)
    m._initialize()
    m._poll_iface()
    m._poll_iface()
    eg25.call = False
    self.cmds.clear()
    assert m._poll_iface() == {"connected": False, "ip_address": ""}
    assert ["ip", "-4", "addr", "flush", "dev", "wwan0"] in self.cmds
    assert eg25.sent.count(svc.DIAL) == 1  # not again right away
    self.t += svc.DIAL_RETRY
    m._poll_iface()
    assert eg25.sent.count(svc.DIAL) == 2
    assert m._poll_iface() == {"connected": True, "ip_address": IP}

  def test_no_qmi_interface(self, mocker):
    eg25 = FakeEG25()
    agnos, m = self._modem(mocker, eg25)
    mocker.patch.object(svc.os.path, "exists", side_effect=lambda p: p == agnos.AT_PORT)
    assert not m._data.start("192.168.225", ["192.168.225.1"])
    assert self.cmds == []
