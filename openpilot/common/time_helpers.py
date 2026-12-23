import datetime
import time
from pathlib import Path

MIN_DATE = datetime.datetime(year=2025, month=2, day=21)
MAX_DATE = datetime.datetime(year=2035, month=1, day=1)

# TOP: launch_chffrplus.sh's clock_floor: a device that started without the time has its clock at the checkout's last commit.
# "<what it was set to> <uptime then>"
CLOCK_FLOOR = Path("/dev/shm/clock_floor")
CLOCK_FLOOR_TOLERANCE = 10.  # s, timed's: it doesn't set the clock for less

def min_date():
  # on systemd systems, the default time is the systemd build time
  systemd_path = Path("/lib/systemd/systemd")
  if systemd_path.exists():
    d = datetime.datetime.fromtimestamp(systemd_path.stat().st_mtime)
    return max(MIN_DATE, d + datetime.timedelta(days=1))
  return MIN_DATE

def clock_at_floor() -> bool:
  """TOP: the clock still runs on from clock_floor's, nothing (NTP, GPS) has set it since: hours or days behind. Taken for the
  time, it was given to the GPS as exact, which then looked for the satellites where they aren't: no fix for the whole drive"""
  try:
    floor, uptime = map(float, CLOCK_FLOOR.read_text().split())
  except (OSError, ValueError):
    return False
  now, up = time.clock_gettime(time.CLOCK_REALTIME), time.clock_gettime(time.CLOCK_BOOTTIME)
  return abs((now - floor) - (up - uptime)) < CLOCK_FLOOR_TOLERANCE

def system_time_valid():
  return min_date() < datetime.datetime.now() < MAX_DATE and not clock_at_floor()
