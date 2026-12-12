"""TOP: launch_chffrplus.sh flashing AGNOS without a screen"""
import os
import re
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

LAUNCH = Path(BASEDIR) / "launch_chffrplus.sh"


def launch_function(name: str) -> str:
  m = re.search(rf"^function {name} {{\n.*?^}}\n", LAUNCH.read_text(), re.M | re.S)
  assert m, name
  return m.group(0)


class TestAgnosFlash(unittest.TestCase):
  """TOP: AGNOS flashed without a screen: retries wait longer and longer, and never two flashes at once"""

  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    t = Path(self.tmp.name)
    self.bin, self.log, self.agnos_py = t / "bin", t / "log", t / "agnos.py"
    self.bin.mkdir()
    (t / "VERSION").write_text("20.6")
    (self.bin / "sudo").write_text(f'#!/bin/bash\necho "sudo $*" >> {self.log}\n')
    self.procs: list[subprocess.Popen] = []

  def tearDown(self):
    for p in self.procs:
      p.kill()
      p.wait()
    self.tmp.cleanup()

  def _flash(self, failures: int) -> list[str]:
    count = Path(self.tmp.name) / "count"
    self.agnos_py.write_text(f"""#!/bin/bash
n=$(( $(cat {count} 2>/dev/null || echo 0) + 1 )); echo $n > {count}
[ $n -gt {failures} ]
""")
    self.agnos_py.chmod(0o755)
    (self.bin / "sleep").write_text(f'#!/bin/bash\necho "sleep $*" >> {self.log}\n')
    (self.bin / "sleep").chmod(0o755)
    (self.bin / "sudo").chmod(0o755)
    script = launch_function("agnos_flash").replace("while true; do sleep 60; done", ":")
    script = script.replace("/VERSION", str(Path(self.tmp.name) / "VERSION")) + "agnos_flash\n"
    env = {**os.environ, "PATH": f"{self.bin}:{os.environ['PATH']}", "AGNOS_PY": str(self.agnos_py), "MANIFEST": "m.json"}
    subprocess.run(["bash", "-c", script], check=True, env=env, capture_output=True, text=True)
    return self.log.read_text().splitlines()

  def test_flashed_first_time(self):
    assert self._flash(0) == ["sudo reboot"]

  def test_retries_wait_longer(self):
    # each failed try can download a partition again: 10 s, doubling, at most 10 min
    log = self._flash(8)
    assert log == [f"sleep {s}" for s in (10, 20, 40, 80, 160, 320, 600, 600)] + ["sudo reboot"], log

  def _flasher(self, ignore_term: bool) -> subprocess.Popen:
    self.agnos_py.write_text("#!/bin/bash\n" + ("trap '' TERM\n" if ignore_term else "") + "while true; do sleep 0.1; done\n")
    self.agnos_py.chmod(0o755)
    p = subprocess.Popen([str(self.agnos_py), "--swap", "m.json"])
    self.procs.append(p)
    time.sleep(0.3)
    return p

  def _stop(self, script: str = "stop_agnos_flash\n", wait_s: int = 5) -> tuple[str, float]:
    env = {**os.environ, "AGNOS_PY": str(self.agnos_py), "AGNOS_STOP_WAIT": str(wait_s)}
    t0 = time.monotonic()
    out = subprocess.run(["bash", "-c", launch_function("stop_agnos_flash") + script], check=True, env=env,
                         capture_output=True, text=True, timeout=30).stdout
    return out, time.monotonic() - t0

  def test_waits_for_the_old_flash_to_end(self):
    p = self._flasher(ignore_term=False)
    out, took = self._stop()
    assert p.poll() is not None and took < 3 and "killing" not in out

  def test_kills_a_flash_that_doesnt_stop(self):
    # one that ignores SIGTERM: SIGKILL after AGNOS_STOP_WAIT, and only then the next flash may start
    p = self._flasher(ignore_term=True)
    out, took = self._stop(wait_s=1)
    assert p.poll() is not None and "killing" in out and took < 5

  def test_stops_the_updater_too(self):
    out, took = self._stop('sleep 100 & pid=$!\nstop_agnos_flash "$pid"\nkill -0 "$pid" 2> /dev/null && echo alive\necho done\n')
    assert out.strip().endswith("done") and "alive" not in out and took < 3

  def test_nothing_running(self):
    _, took = self._stop()
    assert took < 2


if __name__ == "__main__":
  unittest.main()
