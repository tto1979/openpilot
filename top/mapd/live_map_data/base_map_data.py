"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from abc import abstractmethod, ABC

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.constants import CV
from openpilot.top.navd.helpers import coordinate_from_param

# TOP (F-51): past this, a map limit isn't one (255 km/h let a unit mistake through, km/h read as mph). Posted limits go up
# to 150 km/h (some Italian motorways); the 1 km/h over it keeps a posted 150 a limit whatever the rounding in m/s
MAX_SPEED_LIMIT = (150 + 1) * CV.KPH_TO_MS

class BaseMapData(ABC):
  def __init__(self):
    self.params = Params()

    self.sm = messaging.SubMaster(['liveLocationKalman'])
    self.pm = messaging.PubMaster(['liveMapDataTOP'])

    self.localizer_valid = False
    self.last_valid_t: float | None = None  # TOP: when the localizer last had a position
    self.position_fresh = False
    self.last_bearing = None
    self.last_position = coordinate_from_param("LastGPSPositionLLK", self.params)

  @abstractmethod
  def update_location(self) -> None:
    pass

  @abstractmethod
  def get_current_speed_limit(self) -> float:
    pass

  @abstractmethod
  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    pass

  @abstractmethod
  def get_current_road_name(self) -> str:
    pass

  def publish(self) -> None:
    speed_limit = self.get_current_speed_limit()
    next_speed_limit, next_speed_limit_distance = self.get_next_speed_limit_and_distance()

    mapd_top_send = messaging.new_message('liveMapDataTOP')
    # TOP: and the position mapd looked them up at is current, else they're an old road's
    mapd_top_send.valid = bool(self.sm['liveLocationKalman'].gpsOK) and self.position_fresh
    live_map_data = mapd_top_send.liveMapDataTOP

    live_map_data.speedLimitValid = bool(MAX_SPEED_LIMIT > speed_limit > 0) and self.position_fresh
    live_map_data.speedLimit = speed_limit
    live_map_data.speedLimitAheadValid = bool(MAX_SPEED_LIMIT > next_speed_limit > 0) and self.position_fresh
    live_map_data.speedLimitAhead = next_speed_limit
    live_map_data.speedLimitAheadDistance = next_speed_limit_distance
    live_map_data.roadName = self.get_current_road_name()

    self.pm.send('liveMapDataTOP', mapd_top_send)

  def tick(self) -> None:
    self.sm.update(0)
    self.update_location()
    self.publish()
