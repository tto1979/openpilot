"""TOP: navigation from a phone, on the opview server (/nav page, /api/nav/*), so it works without comma prime.

The destination goes in NavDestination, as comma connect's (athenad's setNavDestination): navd routes it whichever
set it. A place is found from:
  - coordinates ("25.0330, 121.5654"),
  - a Google Maps or Apple Maps link (a shared short link is followed to the full one, on Google's and Apple's hosts
    only),
  - a search on Mapbox, with the user's own public token (NavMapboxToken), which also routes and maps when comma
    won't (top/selfdrive/navigation/sources.py).
Recent and favorite places are kept in NavPlaces. The token is never sent back whole, nor logged.
"""
import json
import math
import re
from collections.abc import Callable
from typing import Any
from urllib.parse import parse_qs, unquote, urljoin, urlparse

import requests

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.top.navd.helpers import coordinate_from_param
from openpilot.top.selfdrive.navigation.mapd_offline import mapd_maps_present
from openpilot.top.selfdrive.navigation.sources import MAPBOX_HOST, REFUSED, TOKEN_PARAM, mask_token, offline_map_path, user_token, valid_token

PLACES_PARAM = "NavPlaces"
DESTINATION_PARAM = "NavDestination"
ENABLED_PARAM = "NavigationEnabled"
MAX_RECENT = 10
MAX_FAVORITES = 20
MAX_QUERY = 256  # sent to Mapbox
MAX_LINK = 4096  # a Google Maps place link with its encoded name and data runs past 400
LINK_RE = re.compile(r"https?://[^\s<>\"']+")  # a link in shared text ("<place>\nhttps://maps.app.goo.gl/…")
MAX_NAME = 120
SEARCH_LIMIT = 5
TIMEOUT = 10
MAX_REDIRECTS = 5
SEARCH_URL = MAPBOX_HOST + "/search/searchbox/v1/forward"
TOKEN_CHECK_URL = MAPBOX_HOST + "/tokens/v2"

COORDINATES_RE = re.compile(r"^\s*(-?\d{1,2}(?:\.\d+)?)\s*[,，\s]\s*(-?\d{1,3}(?:\.\d+)?)\s*$")
PLACE_RE = re.compile(r"!3d(-?\d+(?:\.\d+)?)!4d(-?\d+(?:\.\d+)?)")  # the place itself in a Google link's data
AT_RE = re.compile(r"/@(-?\d+(?:\.\d+)?),(-?\d+(?:\.\d+)?)")  # the view's center, near it
PAIR_RE = re.compile(r"^(-?\d+(?:\.\d+)?),\s*(-?\d+(?:\.\d+)?)$")
LINK_QUERY_KEYS = ("q", "query", "destination", "daddr", "ll", "sll", "center", "coordinate")
GOOGLE_HOST_RE = re.compile(r"(^|\.)google\.[a-z]{2,3}(\.[a-z]{2})?$")
SHORT_HOSTS = ("maps.app.goo.gl", "goo.gl")
APPLE_HOSTS = ("maps.apple.com",)


class NavError(Exception):
  """status and a code the /nav page shows in the phone's language, message for everything else"""

  def __init__(self, status: int, code: str, message: str):
    super().__init__(message)
    self.status = status
    self.code = code
    self.message = message


def valid_coordinate(lat: Any, lon: Any) -> tuple[float, float] | None:
  try:
    lat, lon = float(lat), float(lon)
  except (TypeError, ValueError, OverflowError):
    return None
  if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180) or (lat == 0 and lon == 0):
    return None
  return lat, lon


def parse_coordinates(text: str) -> tuple[float, float] | None:
  """latitude, longitude as Google Maps copies them"""
  m = COORDINATES_RE.match(text)
  return valid_coordinate(m[1], m[2]) if m else None


def map_link_host(url: str) -> str | None:
  """A Google Maps or Apple Maps link's host, None for anything else (not fetched)"""
  try:
    parsed = urlparse(url.strip())
  except ValueError:
    return None
  host = (parsed.hostname or "").lower()
  if parsed.scheme not in ("http", "https"):
    return None
  if host in SHORT_HOSTS or host in APPLE_HOSTS or GOOGLE_HOST_RE.search(host):
    return host
  return None


def parse_map_link(url: str) -> tuple[tuple[float, float] | None, str]:
  """The place a full map link names: its coordinates (None if it has none) and its name ('' if none)"""
  parsed = urlparse(url)
  text = unquote(url)
  if (m := PLACE_RE.search(text)) and (c := valid_coordinate(m[1], m[2])):
    coordinates = c
  else:
    coordinates = None
  query = {k: v[0] for k, v in parse_qs(parsed.query).items()}
  name = ""
  for key in LINK_QUERY_KEYS:
    value = query.get(key, "").strip()
    if not value:
      continue
    if (m := PAIR_RE.match(value)) and (c := valid_coordinate(m[1], m[2])):
      coordinates = coordinates or c
    elif key in ("q", "query", "destination", "daddr") and not name:
      name = value
  if (m := re.search(r"/maps/place/([^/@]+)", parsed.path)) is not None:
    place = unquote(m[1]).replace("+", " ").strip()
    if (pm := PAIR_RE.match(place)) and (c := valid_coordinate(pm[1], pm[2])):
      coordinates = coordinates or c
    elif not name:
      name = place
  if coordinates is None and (m := AT_RE.search(text)):
    coordinates = valid_coordinate(m[1], m[2])
  return coordinates, name[:MAX_NAME]


def expand_link(url: str, session=requests) -> str:
  """A shared short link (maps.app.goo.gl) followed to the full link, only while it stays on Google's or Apple's map
  hosts"""
  for _ in range(MAX_REDIRECTS):
    host = map_link_host(url)
    if host is None:
      raise NavError(400, "link_away", "the link leads away from Google Maps or Apple Maps")
    if host not in SHORT_HOSTS:
      return url
    try:
      response = session.get(url, allow_redirects=False, timeout=TIMEOUT)
    except requests.RequestException as e:
      raise NavError(502, "link_failed", f"couldn't open the link ({type(e).__name__})") from None
    location = response.headers.get("Location")
    if response.status_code not in (301, 302, 303, 307, 308) or not location:
      raise NavError(400, "link_no_map", "the short link didn't lead to a map")
    url = urljoin(url, location)
  raise NavError(400, "link_no_map", "too many redirects")


def place(name: str, address: str, lat: float, lon: float) -> dict:
  return {"name": (name or address or f"{lat:.5f}, {lon:.5f}")[:MAX_NAME], "address": (address or "")[:MAX_NAME],
          "latitude": round(lat, 7), "longitude": round(lon, 7)}


class NavAPI:
  def __init__(self, params: Params | None = None, session=None):
    self.params = params or Params()
    self.session = session or requests.Session()

  # *** state ***

  def places(self) -> dict:
    value = self.params.get(PLACES_PARAM)
    try:
      data = json.loads(value) if isinstance(value, (str, bytes)) else value
      recent = [p for p in data.get("recent", []) if self._valid_place(p)][:MAX_RECENT]
      favorites = [p for p in data.get("favorites", []) if self._valid_place(p)][:MAX_FAVORITES]
    except (AttributeError, TypeError, ValueError):
      recent, favorites = [], []
    return {"recent": recent, "favorites": favorites}

  @staticmethod
  def _valid_place(p: Any) -> bool:
    return isinstance(p, dict) and isinstance(p.get("name"), str) and valid_coordinate(p.get("latitude"), p.get("longitude")) is not None

  def _save_places(self, places: dict) -> None:
    self.params.put(PLACES_PARAM, places, block=True)

  def destination(self) -> dict | None:
    value = self.params.get(DESTINATION_PARAM)
    try:
      data = json.loads(value) if isinstance(value, (str, bytes)) else value
      c = valid_coordinate(data["latitude"], data["longitude"])
    except (KeyError, TypeError, ValueError):
      return None
    if c is None:
      return None
    return {"latitude": c[0], "longitude": c[1], "name": str(data.get("place_name") or "")}

  def status(self) -> dict:
    token = user_token(self.params)
    path = offline_map_path()
    try:
      offline = {"present": path.is_file(), "size": path.stat().st_size if path.is_file() else 0}
    except OSError:
      offline = {"present": False, "size": 0}
    offline["mapd"] = mapd_maps_present()  # the maps picked under Offline maps: the map without an archive
    position = coordinate_from_param("LastGPSPositionLLK", self.params)
    return {
      "enabled": self.params.get_bool(ENABLED_PARAM),
      "destination": self.destination(),
      "token": mask_token(token),
      "offline_map": offline,
      "position": {"latitude": position.latitude, "longitude": position.longitude} if position else None,
      **self.places(),
    }

  # *** actions ***

  def set_destination(self, body: dict) -> dict:
    c = valid_coordinate(body.get("latitude"), body.get("longitude"))
    if c is None:
      raise NavError(400, "bad_coordinates", "latitude and longitude required")
    p = place(str(body.get("name") or ""), str(body.get("address") or ""), *c)
    self.params.put(DESTINATION_PARAM, {"latitude": p["latitude"], "longitude": p["longitude"], "place_name": p["name"]}, block=True)
    places = self.places()
    same = (p["latitude"], p["longitude"])
    places["recent"] = [p, *[r for r in places["recent"] if (r["latitude"], r["longitude"]) != same]][:MAX_RECENT]
    self._save_places(places)
    return p

  def clear_destination(self) -> None:
    self.params.remove(DESTINATION_PARAM)

  def set_enabled(self, body: dict) -> dict:
    """NavigationEnabled (the TOP toggle): navd and mapsd run with it, from the next drive or at once while driving. As the
    toggle, it turns opview on too (top_common.apply_toggle)"""
    enabled = body.get("enabled")
    if not isinstance(enabled, bool):
      raise NavError(400, "bad_value", "enabled: true or false")
    # imported here: the settings code is heavy, and the fleet manager (which serves this page too) needs it only for this
    from openpilot.selfdrive.ui.layouts.settings.top_common import apply_toggle
    apply_toggle(self.params, ENABLED_PARAM, enabled, block=True)
    return {"enabled": enabled}

  def actions(self) -> dict[str, Callable[[dict], dict]]:
    """POST /api/nav/<action> with a JSON object, on the opview server and the fleet manager"""
    return {
      "search": self.search,
      "destination": self.set_destination,
      "destination/clear": lambda body: self.clear_destination() or {},
      "favorite": self.favorite,
      "token": self.set_token,
      "enabled": self.set_enabled,
    }

  def favorite(self, body: dict) -> dict:
    places = self.places()
    if body.get("action") == "remove":
      c = valid_coordinate(body.get("latitude"), body.get("longitude"))
      if c is None:
        raise NavError(400, "bad_coordinates", "latitude and longitude required")
      places["favorites"] = [f for f in places["favorites"] if (f["latitude"], f["longitude"]) != (round(c[0], 7), round(c[1], 7))]
    else:
      c = valid_coordinate(body.get("latitude"), body.get("longitude"))
      if c is None:
        raise NavError(400, "bad_coordinates", "latitude and longitude required")
      p = place(str(body.get("name") or ""), str(body.get("address") or ""), *c)
      if len(places["favorites"]) >= MAX_FAVORITES and all((f["latitude"], f["longitude"]) != (p["latitude"], p["longitude"])
                                                          for f in places["favorites"]):
        raise NavError(409, "favorites_full", f"up to {MAX_FAVORITES} favorites")
      places["favorites"] = [p, *[f for f in places["favorites"] if (f["latitude"], f["longitude"]) != (p["latitude"], p["longitude"])]]
    self._save_places(places)
    return places

  def set_token(self, body: dict) -> dict:
    token = body.get("token")
    if token in ("", None):
      self.params.remove(TOKEN_PARAM)
      return {"token": ""}
    token = token.strip() if isinstance(token, str) else token
    if not valid_token(token):
      raise NavError(400, "token_format", "a Mapbox public token (pk.…) is needed")
    assert isinstance(token, str)
    verified = self._check_token(token)
    if verified is False:
      raise NavError(400, "token_invalid", "Mapbox says the token isn't valid")
    self.params.put(TOKEN_PARAM, token, block=True)
    cloudlog.info(f"opview: Mapbox token set ({mask_token(token)})")
    return {"token": mask_token(token), "verified": verified}

  def _check_token(self, token: str) -> bool | None:
    """True or False as Mapbox says, None when it couldn't be asked (saved then: no network on the hotspot yet)"""
    try:
      response = self.session.get(TOKEN_CHECK_URL, params={"access_token": token}, timeout=TIMEOUT)
      code = response.json().get("code")
    except (requests.RequestException, ValueError, AttributeError):
      return None
    if code == "TokenValid":
      return True
    if code in ("TokenInvalid", "TokenExpired", "TokenRevoked", "TokenMalformed") or response.status_code in REFUSED:
      return False
    return None

  def search(self, body: dict) -> dict:
    query = body.get("query")
    if not isinstance(query, str) or not query.strip():
      raise NavError(400, "query_required", "query required")
    query = query.strip()[:MAX_LINK]  # TOP: a link whole, cut it lost its coordinates (a 454-character Google link)
    if (c := parse_coordinates(query)) is not None:
      return {"source": "coordinates", "results": [place("", "", *c)]}
    link = LINK_RE.search(query)
    if link is not None and map_link_host(link[0]) is not None:
      url = expand_link(link[0], self.session)
      coordinates, name = parse_map_link(url)
      if coordinates is not None:
        return {"source": "link", "results": [place(name, "", *coordinates)]}
      if not name:
        raise NavError(400, "link_no_place", "no place in the link")
      query = name  # a link with only the place's name: searched for
    return {"source": "mapbox", "results": self._mapbox_search(query[:MAX_QUERY], str(body.get("language") or ""))}

  def _mapbox_search(self, query: str, language: str) -> list[dict]:
    token = user_token(self.params)
    if token is None:
      raise NavError(409, "needs_token", "searching by name needs a Mapbox token; paste a Google Maps link or coordinates instead")
    params: dict[str, Any] = {"q": query, "access_token": token, "limit": SEARCH_LIMIT}
    position = coordinate_from_param("LastGPSPositionLLK", self.params)
    if position is not None:
      params["proximity"] = f"{position.longitude:.5f},{position.latitude:.5f}"
    if re.fullmatch(r"[a-z]{2}(-[A-Za-z]{2,4})?", language):
      params["language"] = language
    try:
      response = self.session.get(SEARCH_URL, params=params, timeout=TIMEOUT)
      if response.status_code == 422 and "language" in params:  # a language Mapbox doesn't search in
        params = {k: v for k, v in params.items() if k != "language"}
        response = self.session.get(SEARCH_URL, params=params, timeout=TIMEOUT)
    except requests.RequestException as e:
      raise NavError(502, "search_failed", f"Mapbox search failed ({type(e).__name__})") from None  # not the URL: it has the token
    if response.status_code in REFUSED:
      raise NavError(409, "token_refused", "Mapbox refused the token")
    if response.status_code != 200:
      raise NavError(502, "search_failed", f"Mapbox search failed ({response.status_code})")
    try:
      features = response.json().get("features", [])
    except (ValueError, AttributeError):
      raise NavError(502, "search_failed", "Mapbox search failed (not JSON)") from None
    results = []
    for f in features if isinstance(features, list) else []:
      try:
        lon, lat = f["geometry"]["coordinates"][:2]
        props = f.get("properties", {})
      except (KeyError, TypeError, ValueError, AttributeError):
        continue
      if (c := valid_coordinate(lat, lon)) is not None:
        results.append(place(str(props.get("name") or ""), str(props.get("full_address") or props.get("place_formatted") or ""), *c))
    return results
