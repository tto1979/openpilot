import os
import re
import subprocess
import tempfile
import time
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase

LAUNCH = Path(BASEDIR) / "launch_chffrplus.sh"
COMMIT_TIME = 1_800_000_000  # 2027-01-15


def launch_function(name: str) -> str:
  m = re.search(rf"^function {name} {{\n.*?^}}\n", LAUNCH.read_text(), re.M | re.S)
  assert m, name
  return m.group(0)


class TestClockFloor(OpenpilotTestCase):
  """TOP: a clock behind the checkout's last commit is moved up to it, never back"""

  def setup_method(self):
    self.tmp = tempfile.TemporaryDirectory()
    t = Path(self.tmp.name)
    self.repo, self.bin, self.log = t / "repo", t / "bin", t / "log"
    self.repo.mkdir()
    self.bin.mkdir()
    env = {**os.environ, "GIT_COMMITTER_DATE": f"@{COMMIT_TIME} +0000", "GIT_AUTHOR_DATE": f"@{COMMIT_TIME} +0000",
           "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}
    subprocess.run(["git", "init", "-q", str(self.repo)], check=True)
    subprocess.run(["git", "-C", str(self.repo), "commit", "-q", "--allow-empty", "-m", "x"], check=True, env=env)
    # date: FAKE_NOW for +%s, -s is recorded, the rest is the real one
    (self.bin / "date").write_text(f"""#!/bin/bash
case "$*" in
  "+%s") echo "$FAKE_NOW" ;;
  *-s*) echo "date $*" >> {self.log} ;;
  *) exec /bin/date "$@" ;;
esac
""")
    (self.bin / "sudo").write_text('#!/bin/bash\n"$@"\n')
    for f in self.bin.iterdir():
      f.chmod(0o755)

  def teardown_method(self):
    self.tmp.cleanup()

  def _run(self, now: int, repo: Path | None = None) -> str:
    script = launch_function("clock_floor") + "clock_floor\n"
    env = {**os.environ, "PATH": f"{self.bin}:{os.environ['PATH']}", "FAKE_NOW": str(now), "DIR": str(repo or self.repo)}
    subprocess.run(["bash", "-c", script], check=True, env=env, capture_output=True)
    return self.log.read_text() if self.log.exists() else ""

  def test_behind(self):
    # e.g. a comma three back from a power cut on its AGNOS image's time
    assert self._run(COMMIT_TIME - 128 * 86400) == f"date -u -s @{COMMIT_TIME + 1}\n"

  def test_ahead_or_equal(self):
    assert self._run(COMMIT_TIME + 3600) == ""
    assert self._run(COMMIT_TIME) == ""

  def test_no_git(self):
    assert self._run(0, repo=Path(self.tmp.name) / "nowhere") == ""


class TestBuildRecovery(OpenpilotTestCase):
  """TOP: a build cut by a power cut doesn't leave partly written SCons cache files for the next one"""

  def setup_method(self):
    self.tmp = tempfile.TemporaryDirectory()
    t = Path(self.tmp.name)
    self.dir, self.cache, self.marker, self.manager = t / "op", t / "scons_cache", t / "top_build.interrupted", t / "manager"
    for d in (self.dir, self.cache / "ab", self.manager):
      d.mkdir(parents=True)

  def teardown_method(self):
    self.tmp.cleanup()

  def _build(self, build_py: str) -> None:
    """build_openpilot with build.py doing build_py"""
    (self.manager / "build.py").write_text("#!/bin/bash\n" + build_py + "\n")
    (self.manager / "build.py").chmod(0o755)
    fn = launch_function("build_openpilot")
    script = f'BUILD_MARKER="{self.marker}"\nSCONS_CACHE="{self.cache}"\n{fn}build_openpilot\n'
    subprocess.run(["bash", "-c", script], check=True, cwd=self.manager, env={**os.environ, "DIR": str(self.dir)},
                   capture_output=True)

  def _cache(self, name: str) -> Path:
    f = self.cache / "ab" / name
    f.write_text(name)
    return f

  def test_clean_build(self):
    old = self._cache("old")
    self._build(f'echo new > "{self.cache}/ab/new"')
    assert not self.marker.exists()
    assert old.exists() and (self.cache / "ab" / "new").exists()

  def test_power_cut_then_next_boot(self):
    old = self._cache("old")
    (self.dir / ".sconsign.dblite").write_text("x")
    time.sleep(0.05)
    # the build writes to the cache, then the power goes (build.py never returns 0)
    self._build(f'echo partial > "{self.cache}/ab/partial"; echo tmp > "{self.cache}/ab/x.tmp42"; exit 1')
    assert self.marker.exists()
    # next boot: what it wrote goes, with SCons's record of the tree; the older cache stays
    self._build("[ ! -e ../op/.sconsign.dblite ] || exit 1")
    assert old.exists()
    assert not (self.cache / "ab" / "partial").exists() and not (self.cache / "ab" / "x.tmp42").exists()
    assert not (self.dir / ".sconsign.dblite").exists()
    assert not self.marker.exists()

  def test_failed_build_keeps_the_marker(self):
    # a build that fails is cleaned up the same way at the next boot
    self._build("exit 1")
    assert self.marker.exists()

  def test_clock_went_back(self):
    # a marker from the future: no telling which cache files are newer, all of them go
    old = self._cache("old")
    self.marker.touch()
    future = self.marker.stat().st_mtime + 3600
    os.utime(self.marker, (future, future))
    self._build("exit 0")
    assert not old.exists()
    assert not self.marker.exists()


class TestKnownHardware(OpenpilotTestCase):
  """TOP (as StarPilot): this branch's AGNOS goes only on a comma three, 3X or four, any other device keeps its own"""

  def setup_method(self):
    self.tmp = tempfile.TemporaryDirectory()
    t = Path(self.tmp.name)
    self.dir, self.bin, self.log = t / "op", t / "bin", t / "log"
    agnos_py = self.dir / "openpilot/common/hardware/comma/agnos.py"
    agnos_py.parent.mkdir(parents=True)
    self.bin.mkdir()
    # agnos.py --verify: not flashed yet, so the updater runs
    agnos_py.write_text(f'#!/bin/bash\necho "agnos.py $*" >> {self.log}\nexit 1\n')
    (self.bin / "sudo").write_text(f'#!/bin/bash\necho "sudo $*" >> {self.log}\n')
    for f in (agnos_py, self.bin / "sudo"):
      f.chmod(0o755)

  def teardown_method(self):
    self.tmp.cleanup()

  def _boot(self, model: str | None, installed: str = "20.6", wanted: str = "20.8") -> tuple[str, str]:
    t = Path(self.tmp.name)
    (t / "VERSION").write_text(installed)
    if model is not None:
      (t / "model").write_bytes(model.encode() + b"\0")
    script = "".join(launch_function(f) for f in ("device_model", "known_hardware", "agnos_init"))
    script = script.replace("/sys/firmware/devicetree/base/model", str(t / "model")).replace("/VERSION", str(t / "VERSION"))
    script = script.replace("/data/", f"{t}/data/")
    script += f'function agnos_update {{ echo "agnos_update" >> {self.log}; }}\nagnos_init\n'
    env = {**os.environ, "PATH": f"{self.bin}:{os.environ['PATH']}", "DIR": str(self.dir), "AGNOS_VERSION": wanted}
    out = subprocess.run(["bash", "-c", script], check=True, env=env, capture_output=True, text=True).stdout
    return out, self.log.read_text() if self.log.exists() else ""

  def test_known(self):
    for model in ("comma tici", "comma tizi", "comma mici"):
      self.log.unlink(missing_ok=True)
      out, log = self._boot(model)
      assert "agnos.py --verify" in log and "agnos_update" in log, model
      assert "keeping AGNOS" not in out

  def test_unknown(self):
    for model in ("", "comma", "comma tici extra", "comma five", None):
      self.log.unlink(missing_ok=True)
      out, log = self._boot(model)
      assert "agnos.py" not in log and "agnos_update" not in log, model
      assert "keeping AGNOS 20.6" in out
      assert "sudo abctl --set_success" in log  # the rest of agnos_init still runs

  def test_same_version(self):
    out, log = self._boot("comma five", installed="20.8")
    assert "keeping AGNOS" not in out and "agnos.py" not in log
