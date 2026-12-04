#!/usr/bin/env python3
"""TOP: the comma three's modem service on AGNOS 20, run in place of AGNOS's own (launch_chffrplus.sh, tici_modem_service).

AGNOS 20's /usr/comma/modem.py is written for the comma 3X/four. On a comma three's EG25 it leaves two settings that
the modem keeps across reboots and AGNOS versions:
- "usbnet" 1 (ECM). On an older AGNOS, NetworkManager gives the modem's USB Ethernet (usb1) a default route ahead of
  Wi-Fi's, and without a working SIM nothing gets out: no internet, no DNS, no time.
- SIM detection (AT+QSIMDET=1,0). The comma three doesn't wire the SIM tray's detect pin (openpilot only ever sent it
  to the comma 3X), so the modem takes the SIM for removed: no cellular, on any AGNOS.

This runs AGNOS's service with those parts replaced: the modem stays in QMI mode ("usbnet" 0, as main-0.11.2 and the
older branches use it), SIM detection stays off (and is turned off if something left it on), and data goes over the
QMI interface (qmi_wwan, wwan0) in raw-IP mode, the call started with AT$QCRMCALL since AGNOS 20 has no qmicli. The rest
(identity, APN, roaming, polling, /dev/shm/modem, the doorbell) is AGNOS's. If AGNOS's service ever sets those modem
settings anywhere this file doesn't replace, this doesn't run it, and the modem is left alone: no cellular, never ECM.
"""
import ast
import importlib.machinery
import importlib.util
import ipaddress
import logging
import os
import signal
import subprocess
import time
from typing import NoReturn

AGNOS_MODEM = "/usr/comma/modem.py"
# modem settings AGNOS's service may only touch in the methods replaced below
SETTINGS = ("usbnet", "qcautoconnect", "QSIMDET", "QSIMSTAT", "QSCLK")
REPLACED = ("_setup_data", "_configure_eg25")
# what this builds on
MODEM_METHODS = ("__init__", "_initialize", "_read_identity", "_poll_iface", "_at", "_atv", "run", "stop") + REPLACED
GLOBALS = ("AT_PORT", "DIAL_CID", "ECM_LAN")
DIAL = "AT$QCRMCALL=1,1"  # start, RmNet instance 1 (wwan0), IPv4 on profile 1: DIAL_CID
DIAL_RETRY = 15.0
FALLBACK_DNS = ["8.8.8.8", "1.1.1.1"]
log = logging.getLogger("tici_modem")  # to the root logger, which main and AGNOS set up
NO_IDENTITY = {"imei": "", "iccid": "", "mcc_mnc": "", "modem_version": ""}


def _code(node: ast.AST, where: str = ""):
  """(where, node) for everything in the code, where being the class/function it's in. Docstrings aren't code."""
  for child in ast.iter_child_nodes(node):
    if isinstance(child, ast.Expr) and isinstance(child.value, ast.Constant) and isinstance(child.value.value, str):
      continue
    name = where
    if isinstance(child, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
      name = f"{where}.{child.name}" if where else child.name
    yield name, child
    yield from _code(child, name)


def check_agnos_modem(src: str) -> list[str]:
  """What in AGNOS's modem service keeps this from running it. [] if nothing."""
  try:
    tree = ast.parse(src)
  except SyntaxError as e:
    return [f"can't parse it: {e}"]
  classes = {n.name: n for n in tree.body if isinstance(n, ast.ClassDef)}
  if "Modem" not in classes:
    return ["no Modem"]
  methods = {n.name for n in classes["Modem"].body if isinstance(n, ast.FunctionDef)}
  problems = [f"no Modem.{m}" for m in MODEM_METHODS if m not in methods]
  assigned = {t.id for n in tree.body if isinstance(n, (ast.Assign, ast.AnnAssign))
              for t in (n.targets if isinstance(n, ast.Assign) else [n.target]) if isinstance(t, ast.Name)}
  problems += [f"no {g}" for g in GLOBALS if g not in assigned]
  allowed = {f"Modem.{m}" for m in REPLACED}
  for where, n in _code(tree):
    if isinstance(n, ast.Constant) and isinstance(n.value, str) and any(s in n.value for s in SETTINGS) and where not in allowed:
      problems.append(f"{where} sets {n.value!r}")
    # the data session is swapped for RmnetSession right after Modem.__init__
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "EcmSession" and where != "Modem.__init__":
      problems.append(f"{where} makes an EcmSession")
  return problems


def load_agnos_modem(path: str = AGNOS_MODEM):
  loader = importlib.machinery.SourceFileLoader("agnos_modem", path)
  spec = importlib.util.spec_from_loader("agnos_modem", loader)
  assert spec is not None
  module = importlib.util.module_from_spec(spec)
  loader.exec_module(module)
  return module


def _sudo(*cmd: str, quiet: bool = False) -> bool:
  r = subprocess.run(["sudo", *cmd], capture_output=True, text=True)
  if r.returncode != 0 and not quiet:
    log.warning(f"{' '.join(cmd)} failed: {r.stderr.strip()}")
  return r.returncode == 0


def _ipv4(s: str) -> str:
  """s if it's a usable IPv4 address, else "" """
  try:
    a = ipaddress.IPv4Address(s)
  except ValueError:
    return ""
  return "" if a.is_unspecified else s


def make_modem(agnos):
  """AGNOS's Modem class, for a comma three"""

  class RmnetSession:
    """Data over the modem's QMI interface, in place of AGNOS's EcmSession (same interface, plus poll()). wwan0 is
    raw IP, as main-0.11.2 sets it up on AGNOS 19.9: no ARP, so the default route needs no gateway. AT$QCRMCALL
    starts the call on it; nothing keeps that up but this, so a call that's down is started again."""
    IFACE = "wwan0"  # qmi_wwan's name: NetworkManager leaves it alone, and the cellular firewall rules (rules.v4) name it

    def __init__(self, modem):
      self._m = modem
      self._ip = ""
      self._dial_at = 0.0

    def start(self, lan: str, dns: list[str]) -> bool:  # lan, dns: the modem's ECM LAN, not used on QMI
      if not os.path.exists(f"/sys/class/net/{self.IFACE}/qmi/raw_ip"):
        log.warning(f"no QMI interface {self.IFACE}, retrying")
        return False
      self.kill()  # raw IP is set while it's down
      subprocess.run(["sudo", "tee", f"/sys/class/net/{self.IFACE}/qmi/raw_ip"], input="Y", text=True, capture_output=True)
      _sudo("ip", "link", "set", self.IFACE, "up")
      self._dial_at = 0.0
      log.info(f"data on {self.IFACE} (QMI, raw IP)")
      return self.present()

    def present(self) -> bool:
      return os.path.exists(f"/sys/class/net/{self.IFACE}")

    def kill(self):
      if self.present():
        _sudo("ip", "link", "set", self.IFACE, "down", quiet=True)
      self.cleanup()

    def cleanup(self):
      _sudo("ip", "-4", "addr", "flush", "dev", self.IFACE, quiet=True)
      _sudo("ip", "route", "del", "default", "dev", self.IFACE, quiet=True)
      _sudo("ip", "route", "flush", "table", "1000", quiet=True)
      while _sudo("ip", "rule", "del", "table", "1000", quiet=True):  # rules don't have a flush
        pass
      _sudo("resolvectl", "revert", self.IFACE, quiet=True)
      self._ip = ""

    def sleep(self, sleep: bool):
      pass  # the link stays up: nothing here keeps the call across it sleeping

    def poll(self) -> dict:
      m = self._m
      call = m._atv("AT$QCRMCALL?", "$QCRMCALL:")
      if m._silent_since:
        return {}
      if call is None:
        if self._ip:
          log.warning("data call down")
          self.cleanup()
        if time.monotonic() >= self._dial_at:
          self._dial_at = time.monotonic() + DIAL_RETRY
          log.info("starting the data call")
          m._at(DIAL)  # can take longer than an AT answer: then it's up on a later poll
        return {"connected": False, "ip_address": ""}
      ip = _ipv4((m._atv(f"AT+CGPADDR={agnos.DIAL_CID}", "+CGPADDR:") or "").split(",")[-1].strip('" '))
      if not ip:
        return {"connected": False, "ip_address": ""}
      if ip != self._ip and not self._route(ip, self._dns()):
        return {"connected": False, "ip_address": ""}
      return {"connected": True, "ip_address": ip}

    def _dns(self) -> list[str]:
      for line in self._m._at(f"AT+CGCONTRDP={agnos.DIAL_CID}"):
        if line.startswith("+CGCONTRDP:"):
          # <cid>,<bearer>,<apn>,<addr and mask>,<gateway>,<DNS 1>,<DNS 2>,...
          f = [x.strip().strip('"') for x in line.split(":", 1)[1].split(",")]
          if dns := [a for a in f[5:7] if _ipv4(a)]:
            return dns
      return FALLBACK_DNS

    def _route(self, ip: str, dns: list[str]) -> bool:
      self.cleanup()
      for cmd in (["ip", "addr", "add", f"{ip}/32", "dev", self.IFACE],
                  ["ip", "link", "set", self.IFACE, "up"],
                  ["ip", "route", "replace", "default", "dev", self.IFACE, "metric", "1000"],
                  ["ip", "route", "replace", "default", "dev", self.IFACE, "table", "1000"],
                  ["ip", "rule", "add", "from", ip, "table", "1000"]):
        if not _sudo(*cmd):
          self.cleanup()
          return False
      _sudo("resolvectl", "dns", self.IFACE, *dns)
      _sudo("resolvectl", "default-route", self.IFACE, "yes")
      self._ip = ip
      log.info(f"data call up: {ip} on {self.IFACE}, DNS {dns}")
      return True

  class TiciModem(agnos.Modem):
    def __init__(self):
      super().__init__()
      self._data = RmnetSession(self)
      self._restore_tried = False

    def _reset_modem(self) -> bool:
      """True once the modem is gone for the reset, else init would talk to the old one"""
      self._at("AT+CFUN=1,1")
      for _ in range(100):
        if not os.path.exists(agnos.AT_PORT):
          return True
        time.sleep(0.1)
      return False

    def _restore_tici_modem(self) -> bool:
      """Undo what AGNOS's own service left: ECM and SIM detection, in one reset, once. True when there's nothing
      to undo (or it can't be told). Before the identity read, which never finishes while the SIM looks removed."""
      if self._restore_tried:
        return True
      found, cmds = [], []
      v = self._atv('AT+QCFG="usbnet"', "+QCFG:")
      if v is not None and v.split(",")[-1].strip() != "0":
        found.append(f"usbnet {v}")
        cmds += ['AT+QCFG="usbnet",0', 'AT+QCFG="qcautoconnect",0']
      d = self._atv("AT+QSIMDET?", "+QSIMDET:")
      if d is not None and d.split(",")[0].strip() != "0":
        found.append(f"SIM detect {d}")
        cmds.append(f"AT+QSIMDET=0,{d.split(',')[1].strip() if ',' in d else '0'}")
      if not cmds:
        return True
      self._restore_tried = True
      log.warning(f"modem left with {', '.join(found)}, undoing that and resetting the modem")
      for c in cmds:
        self._at(c)
      self._reset_modem()
      return False

    def _read_identity(self):
      if not self._restore_tici_modem():
        return dict(NO_IDENTITY)
      return super()._read_identity()

    def _setup_data(self, modem_version: str) -> bool:
      """AGNOS's, for QMI: "usbnet" 0, no auto-connect (RmnetSession starts the call), SIM detection off, and no
      AT+QSCLK=1 (the link doesn't sleep). Returns False if the modem isn't ready or that took a reset."""
      want = {'"usbnet"': "0", '"qcautoconnect"': "0",
              '"roamservice"': "2" if self._roaming_allowed else "1"}  # data while roaming, or not
      stale = []
      for key, value in want.items():
        if (v := self._atv(f"AT+QCFG={key}", "+QCFG:")) is None:
          log.warning("modem not ready, retrying")
          return False
        if v.split(",")[-1].strip() != value:
          stale.append(f"AT+QCFG={key},{value}")
      if (d := self._atv("AT+QSIMDET?", "+QSIMDET:")) is not None and d.split(",")[0].strip() != "0":
        stale.append(f"AT+QSIMDET=0,{d.split(',')[1].strip() if ',' in d else '0'}")
      if not (contexts := [ln for ln in self._at("AT+CGDCONT?") if ln.startswith("+CGDCONT:")]):
        log.warning("modem not ready, retrying")
        return False
      cid = [[f.strip('"') for f in ln.split(",")[1:3]] for ln in contexts if ln.startswith(f"+CGDCONT: {agnos.DIAL_CID},")]
      if cid != [["IP", self._apn]]:
        stale.append(f'AT+CGDCONT={agnos.DIAL_CID},"IP","{self._apn}"')  # blank lets the carrier supply one via PCO
      if modem_version.startswith("EG25"):
        self._configure_eg25()
      if set(stale) <= set(self._reset_for):  # what's left didn't take with the last reset
        if stale:
          log.warning(f"{stale} didn't take, going on without")
        self._reset_for = stale
        return True
      for c in stale:
        self._at(c)
      log.warning(f"{stale}, resetting the modem to take them")
      if self._reset_modem():
        self._reset_for = stale  # only a reset that happened counts
      return False

    def _configure_eg25(self):
      """AGNOS's, without SIM hot swap (AT+QSIMDET=1,0, AT+QSIMSTAT=1): not wired on the comma three"""
      for c in ('AT+CGDCONT=0,"IP",""',  # clear initial EPS bearer APN (some carriers reject the default)
                # configure modem as data-centric
                'AT+QNVW=5280,0,"0102000000000000"',
                'AT+QNVFW="/nv/item_files/ims/IMS_enable",00',
                'AT+QNVFW="/nv/item_files/modem/mmode/ue_usage_setting",01'):
        self._at(c)

    def _poll_iface(self) -> dict:
      return self._data.poll()

  return TiciModem


def _idle(path: str, problems: list[str]) -> NoReturn:
  log.error(f"not running {path} on the comma three: {'; '.join(problems)}. The modem is left as it is, no cellular")
  while True:  # a service that exits is started again
    time.sleep(3600)


def main(path: str = AGNOS_MODEM):
  logging.basicConfig(level=logging.INFO, format="%(asctime)s.%(msecs)03d %(levelname)-7s modem: %(message)s",
                      datefmt="%H:%M:%S")
  try:
    with open(path) as f:
      if problems := check_agnos_modem(f.read()):
        _idle(path, problems)
  except OSError as e:
    _idle(path, [str(e)])

  agnos = load_agnos_modem(path)
  if agnos.DIAL_CID != 1:
    _idle(path, [f"DIAL_CID is {agnos.DIAL_CID}, {DIAL} dials profile 1"])
  m = make_modem(agnos)()

  def _sig(*_):
    m.running = False

  signal.signal(signal.SIGINT, _sig)
  signal.signal(signal.SIGTERM, _sig)
  log.info(f"comma three: {path} with QMI data, without SIM detection")
  m.run()
  m.stop()


if __name__ == "__main__":
  main()
