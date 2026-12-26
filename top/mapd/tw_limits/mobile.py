"""
TOP: the places where the police often put a mobile speed camera (移動式), to warn of (cameras.py): mobile_cameras.csv, from the lists
新北市 and 臺中市 publish. Not known to be there now, so never a road's limit. What's in the file, and what isn't: README.md
"""
import csv
import os
from dataclasses import dataclass

from openpilot.common.swaglog import cloudlog

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mobile_cameras.csv")
WAYS = {"up": (True,), "down": (False,), "both": (True, False)}  # the kilometres of the cars it's for


@dataclass(frozen=True)
class MobilePlace:
  """on a numbered road at its kilometre, or on a street by its position"""
  road: str
  m: float
  ways: tuple[bool, ...]
  limit: int  # km/h, 0 if the list doesn't say
  lat: float
  lon: float
  heading: int  # build.camera_heading's
  street: str


def mobile_places(path: str = PATH) -> list[MobilePlace]:
  """none without the file, or with one that can't be read"""
  out = []
  try:
    with open(path, newline="", encoding="utf-8") as f:
      for row in csv.DictReader(f):
        road = row["road"]
        out.append(MobilePlace(road, float(row["metres"]) if road else 0., WAYS[row["way"]] if road else (), int(row["limit"]),
                               0. if road else float(row["lat"]), 0. if road else float(row["lon"]), 0 if road else int(row["heading"]),
                               row["street"]))
  except (OSError, LookupError, TypeError, ValueError):
    cloudlog.exception("tw_limits: the mobile cameras can't be read")
    return []
  return out
