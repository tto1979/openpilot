"""
TOP: software updates from the phone (server.py's /api/update): whether there's a newer TOP, and installing it.

Which is the newest: TOP's releases are branches (TOP1001), each one commit whose title has the version ("Update to T.O.P
v1.0.0.1 DEV. - 2026.12.24", tools/release/build_release.sh). Only those commits are fetched (a few 100 KB), into a folder of
their own: nothing in /data/openpilot is touched. By the version in the title, not the branch's name (TOP010110 is 0.10.1.10).
From the repository this TOP came from: ct921's for the users, tto1979's for the test one. A newer commit on the branch it's on
is an update too (a release built again, a development branch).

Installing is updated's (openpilot/system/updated/updated.py), as from the device's Software page: the branch to get, its
SIGHUP to download it, and a reboot, on which launch_chffrplus.sh puts it in place. Only what was found here can be installed, and only
while the car is off. updated runs only then: a car started meanwhile ends the download, and the TOP that's on it stays.

The topview it goes with (top/TOPVIEW) is told of the TOP that's installed, not of a newer one: the app asks for its own update
once the device has its.
"""
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.top.system.opview_api.errors import ApiError

UPDATER = "openpilot.system.updated.updated"
TOPVIEW_FILE = "top/TOPVIEW"  # as it is in the release's commit

RELEASE_RE = re.compile(r"TOP\d+")  # a branch. Not the ones for one device (TOP01019-C3)
TITLE_RE = re.compile(r"Update to T\.O\.P v(?P<title>(?P<version>\d+(?:\.\d+){1,3})\b.*)")  # not "For C3X Only, Update to..."
TOPVIEW_RE = re.compile(r"^topview (?P<version>\d+(?:\.\d+){1,3}):?\s+(?P<url>https://github\.com/[\w.-]+/[\w.-]+)\s*$", re.MULTILINE)
VERSION_RE = re.compile(r"\d+(?:\.\d+)+")
HEAD_RE = re.compile(r"(?P<commit>[0-9a-f]{40})\s+refs/heads/(?P<branch>\S+)")
TAG_RE = re.compile(r"\srefs/tags/v(?P<version>\d+(?:\.\d+){1,3})$", re.MULTILINE)

GIT_TIMEOUT_S = 60.
CHECK_AGAIN_S = 3600.  # asked for the status, the repository is looked at again after this
CHECK_FAILED_S = 60.
CHECK_AT_ONCE_S = 5.  # asked to look again sooner than this after the last time: it isn't
STEP_S = 1.
ANSWER_S = 20.  # for updated to do what it was asked
SETTLED_S = 10.  # idle for as long, what it says it has is what it has: it says so some seconds after it's idle
DOWNLOAD_LIMIT_S = 3 * 3600.  # for all of it, a new AGNOS with it (GBs): updated still there, but stuck
FAILED_S = 5.  # it failed, and didn't begin again: it does at once if it was busy with something else as it was asked
SIGNALS = 3
STATES = {"downloading...": "downloading", "finalizing update...": "finalizing"}  # updated's UpdaterState, here
RESTART_IN_S = 5.  # for the app to be told


@dataclass(frozen=True)
class Commit:
  """the last one of a branch"""
  branch: str
  commit: str
  date: int  # s since 1970
  summary: str  # its title
  version: str = ""  # "1.0.0.1 DEV. - 2026.12.24", "" for one that isn't a release's
  model: str = ""

  @property
  def release(self) -> bool:
    return bool(self.version and RELEASE_RE.fullmatch(self.branch))


def numbers(version: str) -> tuple[int, ...]:
  """"1.0.0.1 DEV. - 2026.12.24 (Scarab Model)" -> (1, 0, 0, 1), to compare"""
  m = VERSION_RE.search(version or "")
  parts = [int(p) for p in m[0].split(".")] if m else []
  return tuple((parts + [0] * 4)[:4])


def topview_of(text: str) -> tuple[str, str]:
  """(version, where to get it)"""
  m = TOPVIEW_RE.search(text)
  return (m["version"], m["url"]) if m else ("", "")


def commit_of(branch: str, commit: str, date: int, message: str) -> Commit:
  paragraphs = [p.strip() for p in message.strip().split("\n\n")]
  summary = paragraphs[0].split("\n")[0][:120]
  m = TITLE_RE.fullmatch(summary)
  model = paragraphs[1] if m and len(paragraphs) > 1 and "\n" not in paragraphs[1] and ":" not in paragraphs[1] else ""
  return Commit(branch, commit, date, summary, m["title"].strip() if m else "", model[:60])


def why(exception: str) -> str:
  """updated's LastUpdateException, the command and all it printed, in a line: git's "fatal: ...", else the last"""
  lines = [line.strip() for line in exception.split("\n") if line.strip()]
  return next((line for line in lines if line.startswith("fatal:")), lines[-1] if lines else "")[:200]


def git(*args: str, cwd: str) -> str:
  """never asks for anything, and ends in time, with what it started (git-remote-https)"""
  env = {**os.environ, "GIT_TERMINAL_PROMPT": "0", "GIT_SSH_COMMAND": "ssh -o BatchMode=yes -o ConnectTimeout=10", "LC_ALL": "C"}
  process = subprocess.Popen(["git", *args], cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             start_new_session=True)
  try:
    out, err = process.communicate(timeout=GIT_TIMEOUT_S)
  except subprocess.TimeoutExpired:
    os.killpg(process.pid, signal.SIGKILL)
    process.communicate()
    raise
  if process.returncode != 0:
    raise subprocess.CalledProcessError(process.returncode, args[0], stderr=err.decode("utf-8", "replace")[-500:])
  return out.decode("utf-8", "replace")


def topviews(url: str) -> set[str]:
  """the versions of topview that are out, by their tags. Without an answer none: the app then opens the page with all of them"""
  try:
    return {m["version"] for m in TAG_RE.finditer(git("ls-remote", "--tags", "--refs", url, cwd=tempfile.gettempdir()))}
  except (OSError, subprocess.SubprocessError):
    return set()


def look(branch: str, installed: str, basedir: str = BASEDIR) -> list[Commit]:
  """the releases there are, and the last commit of the branch this TOP is on if it isn't the one installed"""
  remote = git("remote", "get-url", "origin", cwd=basedir).strip()
  heads = {m["branch"]: m["commit"] for m in HEAD_RE.finditer(git("ls-remote", "--heads", "origin", cwd=basedir))}
  wanted = [b for b in heads if RELEASE_RE.fullmatch(b)]
  if branch in heads and heads[branch] != installed and branch not in wanted:
    wanted.append(branch)
  if not wanted:
    return []
  with tempfile.TemporaryDirectory(prefix="top_releases") as repo:
    git("init", "-q", "--bare", cwd=repo)
    git("remote", "add", "origin", remote, cwd=repo)
    git("fetch", "-q", "--depth=1", "--filter=tree:0", "--no-tags", "origin", *(f"+refs/heads/{b}:refs/found/{b}" for b in wanted), cwd=repo)
    listed = git("for-each-ref", "--format=%(refname)%00%(objectname)%00%(committerdate:unix)%00%(contents)%01", "refs/found", cwd=repo)
  found = []
  for entry in listed.split("\x01"):
    if entry.strip():
      ref, commit, date, message = entry.lstrip("\n").split("\x00", 3)
      found.append(commit_of(ref.removeprefix("refs/found/"), commit, int(date), message))
  return found


def updaters() -> Iterator[int]:
  """updated's pid. Not a child of its own that is about to be git"""
  for pid in filter(str.isdigit, os.listdir("/proc")):
    try:
      with open(f"/proc/{pid}/cmdline", "rb") as f:
        if UPDATER.encode() in f.read() and os.getpgid(int(pid)) == int(pid):
          yield int(pid)
    except (OSError, ValueError):
      continue


def updater_running() -> bool:
  return any(True for _ in updaters())


def updater_signal(sig: signal.Signals) -> bool:
  """sent to updated, once it takes it: just started, it would end by it. False without one"""
  for pid in updaters():
    try:
      with open(f"/proc/{pid}/status") as f:
        caught = int(next(line for line in f if line.startswith("SigCgt:")).split()[1], 16)
      if caught >> (sig - 1) & 1:
        os.kill(pid, sig)
        return True
    except (OSError, StopIteration, ValueError):
      continue
  return False


def not_with_the_next_boot() -> None:
  """what updated has finalized isn't swapped in (launch_chffrplus.sh) until it has finalized one again"""
  from openpilot.system.updated.updated import set_consistent_flag
  set_consistent_flag(False)


class UpdateAPI:
  def __init__(self, params: Params, basedir: str = BASEDIR, send: Callable[[signal.Signals], bool] = updater_signal,
               now: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
               drop: Callable[[], None] = not_with_the_next_boot, running: Callable[[], bool] = updater_running):
    self.params = params
    self.basedir = basedir
    self._send = send
    self._now = now
    self._sleep = sleep
    self._drop = drop
    self._running = running
    self._lock = threading.Lock()
    self._found: list[Commit] = []
    self._topviews: set[str] = set()  # the versions that are out
    self._checking = False
    self._checked_t: float | None = None  # the last time it worked
    self._asked_t: float | None = None
    self._check_failed = False
    self._job = ""  # what an update asked for here is at: starting, downloading, finalizing, restarting. "" for none
    self._job_branch = ""
    self._job_commit = ""
    self._failed = ""  # the last one's: a code, and what git or AGNOS's flashing said
    self._error = ""

  # *** what there is ***

  @property
  def offroad(self) -> bool:
    return self.params.get_bool("IsOffroad")

  def _topview(self) -> tuple[str, str]:
    try:
      with open(os.path.join(self.basedir, TOPVIEW_FILE)) as f:
        return topview_of(f.read())
    except OSError:
      return "", ""

  def installed(self) -> dict:
    """topview_out: whether the one it goes with can be downloaded"""
    topview, url = self._topview()
    return {"version": self.params.get("Version") or "", "branch": self.params.get("GitBranch") or "",
            "commit": (self.params.get("GitCommit") or "")[:7], "topview": topview, "topview_url": url, "topview_out": topview in self._topviews}

  def updates(self) -> list[tuple[str, Commit]]:
    """a newer release first, then a newer commit of the branch it's on"""
    version, branch, commit = (self.params.get(k) or "" for k in ("Version", "GitBranch", "GitCommit"))
    updates = []
    newest = max((c for c in self._found if c.release), key=lambda c: (numbers(c.version), c.date), default=None)
    if newest is not None and numbers(newest.version) > numbers(version):
      updates.append(("release", newest))
    same = next((c for c in self._found if c.branch == branch), None)
    if same is not None and commit and same.commit != commit and all(c is not same for _, c in updates):
      updates.append(("branch", same))
    return updates

  def ready(self) -> dict | None:
    """what updated has downloaded, for the next boot"""
    if not self.params.get_bool("UpdateAvailable"):
      return None
    parts = [p.strip() for p in (self.params.get("UpdaterNewDescription") or "").split(" / ")]  # version / branch / commit / date
    return {"version": parts[0], "branch": parts[1], "commit": parts[2]} if len(parts) == 4 else None

  def status(self) -> dict:
    self._check_if_due()
    state = self._job
    if not state and self.offroad:  # what it's doing by itself, or asked on the device. Onroad it isn't running, whatever it said last
      state = STATES.get(self.params.get("UpdaterState") or "", "")
      if state and not self._running():  # nor once it's gone
        state = ""
    return {
      "offroad": self.offroad,
      "disabled": self.params.get_bool("DisableUpdates"),
      "metered": self.params.get_bool("NetworkMetered"),
      "installed": self.installed(),
      "updates": [{"kind": kind, "branch": c.branch, "commit": c.commit[:7], "version": c.version, "model": c.model, "date": c.date,
                   "summary": c.summary, "release": c.release} for kind, c in self.updates()],
      "checking": self._checking,
      "checked_ago": round(self._now() - self._checked_t) if self._checked_t is not None else None,
      "check_failed": self._check_failed,
      "state": state,
      "target": self._job_branch,
      "target_commit": self._job_commit,
      "ready": self.ready(),
      "failed": self._failed,
      "error": self._error,
    }

  def actions(self) -> dict[str, Callable[[dict], dict]]:
    return {"check": self.check, "start": self.start, "install": self.install}

  # *** looking for one ***

  def _check_if_due(self) -> None:
    """not while driving: it can wait"""
    if not self.offroad or self._job:
      return
    ago = self._now() - self._asked_t if self._asked_t is not None else None
    if ago is None or ago > (CHECK_FAILED_S if self._check_failed else CHECK_AGAIN_S):
      self._check()

  def check(self, body: dict) -> dict:
    """not while driving, it can wait: each time git asks the repository and fetches what's new"""
    if not self.offroad:
      raise ApiError(409, "onroad", "not while driving")
    if not self._job and (self._asked_t is None or self._now() - self._asked_t >= CHECK_AT_ONCE_S):
      self._check()
    return self.status()

  def _check(self) -> None:
    with self._lock:
      if self._checking:
        return
      self._checking = True
      self._asked_t = self._now()
    threading.Thread(target=self._look, daemon=True, name="opview_update_check").start()

  def _look(self) -> None:
    try:
      self._found = look(self.params.get("GitBranch") or "", self.params.get("GitCommit") or "", self.basedir)
      if url := self._topview()[1]:
        self._topviews = topviews(url)
      self._checked_t, self._check_failed = self._now(), False
    except (OSError, ValueError, subprocess.SubprocessError) as e:
      self._check_failed = True
      cloudlog.warning(f"opview: looking for updates failed: {type(e).__name__} {getattr(e, 'stderr', '') or ''}")
    finally:
      self._checking = False

  # *** installing it ***

  def _begin(self, state: str, branch: str, commit: str) -> None:
    """one at a time, and only parked"""
    with self._lock:
      if self._job:
        raise ApiError(409, "update_busy", "an update is being installed")
      if not self.offroad:
        raise ApiError(409, "onroad", "not while driving")
      self._job, self._job_branch, self._job_commit, self._failed, self._error = state, branch, commit, "", ""

  def _end(self, failed: str = "", error: str = "") -> None:
    if failed:
      cloudlog.warning(f"opview: update to {self._job_branch}: {failed} {error}")
    self._failed, self._error, self._job = failed, error, ""

  def start(self, body: dict) -> dict:
    """{"branch", "commit"}, one of the updates found: downloaded, then the device restarts with it"""
    asked = next((c for _, c in self.updates() if c.branch == body.get("branch") and c.commit[:7] == body.get("commit")), None)
    if asked is None:
      raise ApiError(409, "update_gone", "not one of the updates found, look again")
    if self.params.get_bool("DisableUpdates"):
      raise ApiError(409, "update_disabled", "updates are turned off on this device")
    self._begin("starting", asked.branch, asked.commit[:7])
    cloudlog.info(f"opview: update to {asked.branch} {asked.commit[:7]} asked for")
    self._start_thread(self._update, asked)
    return self.status()

  def install(self, body: dict) -> dict:
    """what's downloaded already: the device restarts with it. {"branch", "commit"}: the one the app shows (an older
    app doesn't say)"""
    if (ready := self.ready()) is None:
      raise ApiError(409, "update_gone", "nothing is downloaded")
    if any(body.get(k) not in (None, ready[k]) for k in ("branch", "commit")):
      raise ApiError(409, "update_gone", "another one was downloaded since, look again")
    if self.params.get_bool("DisableUpdates"):
      raise ApiError(409, "update_disabled", "updates are turned off on this device")
    self._begin("restarting", ready["branch"], ready["commit"])
    self._start_thread(self._restart, ready["branch"], ready["commit"], False)
    return self.status()

  def _start_thread(self, run: Callable, *args) -> None:
    def guarded() -> None:
      try:
        run(*args)
      except Exception as e:
        cloudlog.exception("opview: update")
        self._end("update_failed", type(e).__name__)
    threading.Thread(target=guarded, daemon=True, name="opview_update").start()

  def _is_ready(self, asked: Commit, downloaded: bool) -> bool:
    """the one asked for, or, pushed again meanwhile, what was downloaded since from its branch"""
    ready = self.ready()
    return ready is not None and ready["branch"] == asked.branch and (downloaded or ready["commit"] == asked.commit[:7])

  def _update(self, asked: Commit) -> None:
    if not self._is_ready(asked, False):
      if (failed := self._download(asked)) is not None:
        self._undo(asked.branch)
        return self._end(*failed)
    self._restart(asked.branch, asked.commit[:7], True)

  def _undo(self, branch: str) -> None:
    """as it was: updated goes on with the branch the device is on, and what it got of another one, only for this, isn't installed
    with the next boot. The device's own one is kept up with by updated, as ever, and one chosen on the device meanwhile stays"""
    own = self.params.get("GitBranch") or ""
    if self.params.get("UpdaterTargetBranch") == branch:
      self.params.put("UpdaterTargetBranch", own, block=True)
    ready = self.ready()
    if ready is not None and ready["branch"] == branch != own:
      self._drop()
      self.params.put_bool("UpdateAvailable", False, block=True)

  def _download(self, asked: Commit) -> tuple[str, str] | None:
    """why it failed"""
    def ask() -> bool:
      self.params.put("UpdaterTargetBranch", asked.branch, block=True)
      return self._send(signal.SIGHUP)

    self.params.remove("LastUpdateException")
    signals, busy, idle_t = int(ask()), False, self._now()
    asked_t = running_t = self._now()
    while True:
      self._sleep(STEP_S)
      if not self.offroad:
        return "update_onroad", ""
      if self._now() - asked_t > DOWNLOAD_LIMIT_S:
        return "update_no_answer", ""
      if self._running():
        running_t = self._now()
      state = self.params.get("UpdaterState") or "idle"
      if state != "idle":
        # updated gone while it was busy (it crashed, or was killed: nothing starts it again before the next drive) leaves this for
        # good: it was waited for as long, and every update after it refused, one going on
        if self._now() - running_t > ANSWER_S:
          return "update_no_answer", ""
        idle_t = self._now()
        busy = busy or state == "downloading..."
        self._job = STATES.get(state) or self._job
        continue
      # another commit of its branch only once updated is done: it says it's idle before it says what it has now, and goes on at
      # once with what it was asked while it was busy with one before that
      if self._is_ready(asked, busy and self._now() - idle_t > SETTLED_S):
        return None
      error = why(self.params.get("LastUpdateException") or "")
      if error and self._now() - idle_t > FAILED_S:
        return "update_failed", error
      if self._now() - idle_t > ANSWER_S:
        if signals >= SIGNALS:
          return "update_no_answer", ""
        # it isn't up yet (just parked), or was busy with something else as it was asked
        signals, idle_t = signals + 1, self._now()
        ask()

  def _stopped(self, branch: str, commit: str, asked_for: bool) -> bool:
    """whether it isn't to be installed after all: updates were turned off during the download, or what's downloaded isn't what the
    driver said yes to. updated gets the branch, and it may have been pushed again since it was looked at: then it's asked again,
    among the updates once they're looked at again"""
    ready = self.ready()
    if ready is None:  # updated began to download again meanwhile
      self._end("update_failed", "not downloaded any more")
      return True
    if self.params.get_bool("DisableUpdates"):
      failed = "update_disabled", ""
    elif (ready["branch"], ready["commit"]) != (branch, commit):
      self._asked_t = None
      failed = "update_changed", f"{ready['branch']} {ready['commit']}, not {commit}"
    else:
      return False
    if asked_for:
      self._undo(branch)
    self._end(*failed)
    return True

  def _restart(self, branch: str, commit: str, asked_for: bool) -> None:
    """asked_for: it was downloaded for this, not by updated itself or from the device's settings"""
    if self._stopped(branch, commit, asked_for):
      return
    self._job = "restarting"
    self._sleep(RESTART_IN_S)
    if self._stopped(branch, commit, asked_for):  # before the car: what's left there is installed with the next boot
      return
    if not self.offroad:  # started just now: with that boot then
      return self._end("update_onroad")
    cloudlog.warning(f"opview: restarting to install {self._job_branch}")
    self.params.put_bool("DoReboot", True, block=True)
