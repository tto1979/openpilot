"""
TOP: the update of tw_limits' data, from the government's sites: mapd_manager runs it (UpdateRunner) when the settings
ask for it (TwLimitsUpdate), as a process of its own: reading the files takes a few seconds of a core. How it goes is in
TwLimitsStatus, for the settings on the device and in the app.

With --ship, on a computer: the data shipped with this branch, made anew (python -m openpilot.top.mapd.tw_limits.update --ship).
"""
import datetime
import os
import subprocess
import sys
from collections.abc import Callable
from typing import TYPE_CHECKING

import requests

from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid
from openpilot.top.mapd.tw_limits import GROUPS, SHIPPED_PATH, VERSION, build, installed_path, newest_data, read_data, write_data
from openpilot.top.mapd.tw_limits.sources import SOURCES, DownloadError, download

if TYPE_CHECKING:
  from openpilot.common.params import Params

DATE_PARAM = "TwLimitsDate"
UPDATE_PARAM = "TwLimitsUpdate"
STATUS_PARAM = "TwLimitsStatus"
TIMEOUT_S = 15 * 60.  # the whole update
# a file much shorter than the last one's isn't whole: the last data is kept
MIN_SHARE = 0.7

READERS: dict[str, Callable[..., dict]] = {"provincial": build.provincial, "freeway": build.freeway, "cameras": build.cameras,
                                           "taipei": build.taipei}


def updated(fetch: Callable[[str], bytes], current: dict | None, today: str, step: Callable[[int, int], None]) -> tuple[dict | None, dict[str, str], bool]:
  """(the data, why each group that has no new one hasn't, whether there was no connection at all). None if nothing is new"""
  groups, failed, offline = {}, {}, True
  done = 0
  for group in GROUPS:
    keys = [key for key, source in SOURCES.items() if source.group == group]
    try:
      files = []
      for key in keys:
        step(done, len(SOURCES))
        files.append(fetch(key))
        offline = False
        done += 1
      new = READERS[group](*files)
      had = (current or {}).get(group, {}).get("count", 0)
      if new["count"] < MIN_SHARE * had:
        raise build.BuildError(f"{new['count']} of {had}")
      groups[group] = new | {"date": today}
    except (DownloadError, build.BuildError) as e:
      offline = offline and isinstance(e, DownloadError) and e.offline
      failed[group] = str(e)
    except Exception as e:  # a file it can't read is no reason to stop the others
      cloudlog.exception(f"tw_limits: {group}")
      offline = False
      failed[group] = f"{type(e).__name__}: {e}"
    if group in failed:
      cloudlog.warning(f"tw_limits: {group} not updated: {failed[group]}")
      done = sum(source.group in GROUPS[:GROUPS.index(group) + 1] for source in SOURCES.values())
  if not groups:
    return None, failed, offline
  return {g: (current or {}).get(g, {"count": 0}) for g in GROUPS} | groups | {"version": VERSION, "built": today}, failed, False


def ship() -> int:
  with requests.Session() as session:
    data, failed, _ = updated(lambda key: download(session, SOURCES[key]), read_data(SHIPPED_PATH), datetime.date.today().isoformat(),
                              lambda done, total: print(f"{done}/{total}", flush=True))
  if data is not None:
    write_data(data, SHIPPED_PATH)
    print({g: data[g]["count"] for g in GROUPS})
  print("not updated:", failed)
  return 1 if failed else 0


def main() -> None:
  from openpilot.common.params import Params
  params = Params()

  def status(state: str, **kwargs) -> None:
    params.put(STATUS_PARAM, {"state": state, **kwargs}, block=True)

  today = datetime.date.today().isoformat() if system_time_valid() else ""
  if not today:
    status("failed", reason="time")
    return
  with requests.Session() as session:
    data, failed, offline = updated(lambda key: download(session, SOURCES[key]), newest_data(), today,
                                    lambda done, total: status("running", done=done, total=total))
  if data is None:
    status("failed", reason="offline" if offline else "sources", failed=sorted(failed))
    return
  try:
    os.makedirs(os.path.dirname(installed_path()), exist_ok=True)
    write_data(data, installed_path())
  except OSError:
    cloudlog.exception("tw_limits: can't write the data")
    status("failed", reason="storage")
    return
  cloudlog.warning(f"tw_limits: updated, {({g: data[g]['count'] for g in GROUPS})}, not {sorted(failed)}")
  status("done", failed=sorted(failed))


def lower_priority(pid: int) -> None:
  """mapd_manager is a real time process and what it starts is too: the update runs when nothing else does"""
  try:
    if sys.platform == "linux":
      os.sched_setscheduler(pid, os.SCHED_OTHER, os.sched_param(0))
    os.setpriority(os.PRIO_PROCESS, pid, 19)
  except OSError:
    cloudlog.exception("tw_limits: can't lower the update's priority")


class UpdateRunner:
  """mapd_manager's: starts the update when it's asked for, one at a time, and says so if it ended without a word. And
  the date of the data in use, for the settings"""
  def __init__(self, params: "Params"):
    self.params = params
    self.process: subprocess.Popen | None = None
    self.started = 0.
    self.date: str | None = None
    if (params.get(STATUS_PARAM) or {}).get("state") == "running":
      params.remove(STATUS_PARAM)  # of a mapd_manager that's gone

  def update(self, now: float, date: str) -> None:
    if date != self.date:
      self.date = date
      self.params.put(DATE_PARAM, date)
    if self.process is not None:
      if self.process.poll() is None:
        if now - self.started < TIMEOUT_S:
          return
        self.process.kill()
        self.process.wait()
      if self.process.returncode != 0:
        cloudlog.error(f"tw_limits: the update ended with {self.process.returncode}")
        self.params.put(STATUS_PARAM, {"state": "failed", "reason": "sources"})
      self.process = None
    if not self.params.get_bool(UPDATE_PARAM):
      return
    self.params.put_bool(UPDATE_PARAM, False, block=True)
    self.params.put(STATUS_PARAM, {"state": "running", "done": 0, "total": len(SOURCES)}, block=True)
    self.process = subprocess.Popen([sys.executable, "-m", "openpilot.top.mapd.tw_limits.update"], stdin=subprocess.DEVNULL)
    lower_priority(self.process.pid)
    self.started = now


if __name__ == "__main__":
  if "--ship" in sys.argv[1:]:
    sys.exit(ship())
  main()
