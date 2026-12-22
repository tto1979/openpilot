"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

from openpilot.cereal import log
from openpilot.top.mapd.live_map_data.base_map_data import BaseMapData
from openpilot.top.navd.helpers import Coordinate

# TOP: a position older than this isn't where the car is, nor the speed limit mapd looked up there current
POSITION_STALE_S = 5.

# TOP (B-08): s after the position came back (a new drive, the localizer back after a tunnel), or a mapd (re)started,
# before mapdOut is the position's: mapd (v2) reads the GPS itself, 20 times a second, and until then still has the old
# road (or the last drive's message is what's there)
OUTPUTS_SETTLE_S = 1.


def valid_position(lat: float, lon: float) -> bool:
  return math.isfinite(lat) and math.isfinite(lon) and abs(lat) <= 90. and abs(lon) <= 180.


def finite_number(value) -> float | None:
  """a number that's finite, else None (true/false aren't numbers here). TOP (B-33): an integer too big for a float
  (400 digits) raised OverflowError in isfinite"""
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  try:
    number = float(value)
  except OverflowError:
    return None
  return number if math.isfinite(number) else None


class OsmMapData(BaseMapData):
  """TOP: liveMapDataTOP from pfeiferj's mapd (v2), its mapdOut (msgq). mapd v1 wrote params in /dev/shm/params, and
  read the position from LastGPSPosition, written here; v2 reads the GPS itself"""
  def __init__(self):
    super().__init__()
    self.seen_mapd_pid: int | None = -1  # none yet: the first tick starts the settling
    self.settle_since = 0.

  def update_outputs_current(self, now: float, position_came_back: bool) -> None:
    pid = self.mapd_pid()
    if pid != self.seen_mapd_pid or position_came_back:
      self.seen_mapd_pid = pid
      self.settle_since = now
    # (F-06, B-08) and from a mapd that's sending: SubMaster keeps its last message, an old road's, after it stopped
    self.outputs_current = bool(pid is not None and now - self.settle_since >= OUTPUTS_SETTLE_S
                                and self.sm.alive['mapdOut'] and self.sm.valid['mapdOut'])

  def update_location(self) -> None:
    location = self.sm['liveLocationKalman']
    position = list(location.positionGeodetic.value)
    # TOP (F-39): from a localizer that's still sending: SubMaster keeps its last message, whose position kept looking
    # current after it stopped. And one that's a place
    # (B-38) and from GPS: dead reckoning without it (a tunnel, the GPS lost) passed for tens of seconds before
    self.localizer_valid = bool(self.sm.alive['liveLocationKalman'] and location.status == log.LiveLocationKalman.Status.valid
                                and location.gpsOK and location.positionGeodetic.valid and len(position) >= 2
                                and valid_position(*position[:2]))

    now = time.monotonic()
    if self.localizer_valid:
      self.last_position = Coordinate(position[0], position[1])
      self.last_valid_t = now

    # TOP: the position saved from an earlier drive, or the last one before the localizer lost it, isn't where the car is
    was_fresh = self.position_fresh
    self.position_fresh = self.last_valid_t is not None and now - self.last_valid_t < POSITION_STALE_S
    self.update_outputs_current(now, self.position_fresh and not was_fresh)

  def get_current_speed_limit(self) -> float:
    limit = finite_number(self.sm['mapdOut'].speedLimit)  # TOP (B-33): what isn't a finite number is none
    return limit if limit is not None and limit > 0. else 0.

  def get_current_road_name(self) -> str:
    return str(self.sm['mapdOut'].roadName or "")

  def get_road_known(self) -> bool:
    """mapd has the car on a road: its tile loaded, a way chosen (one with no limit too). Not while it found none"""
    out = self.sm['mapdOut']
    return bool(out.tileLoaded and out.wayId != 0 and str(out.waySelectionType) != "fail")

  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    """(the limit ahead, m to where it starts), (0, 0) for none. mapd (v2) gives the distance along the road (v1 a
    place, the distance taken here in a straight line). TOP (F-44): none either without a distance that's a number
    ahead: a limit at a distance of 0 or behind would show as starting here"""
    out = self.sm['mapdOut']
    limit, distance = finite_number(out.nextSpeedLimit), finite_number(out.nextSpeedLimitDistance)
    if limit is None or limit <= 0. or distance is None or distance <= 0.:
      return 0., 0.
    return limit, distance
