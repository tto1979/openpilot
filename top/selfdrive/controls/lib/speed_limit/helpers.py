"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.common.constants import CV

GPS_SERVICES = ("gpsLocationExternal", "gpsLocation")


def gps_service(sm, preferred: str) -> str:
  """TOP (B-27): the GPS service to read from sm: preferred (get_gps_location_service, UbloxAvailable as read at start),
  or the other one when sm is a SubMaster without it. plannerd and its controllers each read UbloxAvailable: one
  flipped in between (manager writes it) had them read a service plannerd didn't subscribe, a KeyError every frame"""
  services = getattr(sm, "services", None)
  if isinstance(services, list) and preferred not in services:
    other = next((s for s in GPS_SERVICES if s != preferred and s in services), None)
    if other is not None:
      return other
  return preferred


def message_age(sm, service: str, now_service: str = "modelV2") -> float:
  """TOP (B-25): s from the service's last message to now_service's (the planner runs on modelV2's), by the messages'
  own times. 0 when they aren't there: the maneuver tests' dict of messages, a test's stand-in"""
  times = getattr(sm, "logMonoTime", None)
  if not isinstance(times, dict) or not times.get(service) or not times.get(now_service):
    return 0.
  return max(0., (times[now_service] - times[service]) * 1e-9)


def compare_cluster_target(v_cruise_cluster: float, target_set_speed: float, is_metric: bool) -> tuple[bool, bool]:
  speed_conv = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
  v_cruise_cluster_conv = round(v_cruise_cluster * speed_conv)
  target_set_speed_conv = round(target_set_speed * speed_conv)

  req_plus = v_cruise_cluster_conv < target_set_speed_conv
  req_minus = v_cruise_cluster_conv > target_set_speed_conv

  return req_plus, req_minus
