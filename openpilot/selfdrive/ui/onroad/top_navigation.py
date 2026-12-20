"""TOP: navigation on the comma 3 / 3X driving screen, a panel on the right like the comma four's
(selfdrive/ui/mici/onroad/navigation.py): the next turn, its distance and road, the route map mapsd renders, and the
time and distance left. Shown with navigation on (NavigationEnabled) and a destination set."""
import itertools
from collections.abc import Callable

import numpy as np
import raylib_nb as rl

from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.renderer import SIZE
from openpilot.selfdrive.ui.mici.onroad.navigation import MAP_COLORS, STALE_SECONDS, format_distance
from openpilot.selfdrive.ui.onroad.cameraview import CONNECTION_RETRY_INTERVAL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignmentVertical, gui_app
from openpilot.system.ui.lib.runtime_font import RuntimeFont
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

PANEL_WIDTH = 620
PADDING = 24
HEADER_HEIGHT = 230
FOOTER_HEIGHT = 90
ARROW_SCALE = 3.4
ROAD_SIZE = 46
BACKGROUND = rl.Color(7, 13, 18, 255)
ACCENT = rl.Color(155, 230, 185, 255)
MUTED = rl.Color(162, 175, 185, 255)

WAITING_TEXT = tr_noop("Waiting for route")
GPS_TEXT = tr_noop("GPS fix")
ROUTE_TEXT = tr_noop("Route")
MAP_TEXT = tr_noop("Map")
YES_TEXT = tr_noop("yes")
NO_TEXT = tr_noop("no")
REMAINING_TEXT = tr_noop("{minutes} min · {distance}")


def ellipsize(text: str, max_width: float, width_of: Callable[[str], float]) -> str:
  """text cut at the end with ... to fit max_width (as top_hud.py's road name)"""
  if width_of(text) <= max_width:
    return text
  while text and width_of(text + "...") > max_width:
    text = text[:-1]
  return text + "..."


def navigation_shown(enabled: bool, destination_set: bool) -> bool:
  return enabled and destination_set


def split_rect(rect: rl.Rectangle, shown: bool) -> tuple[rl.Rectangle, rl.Rectangle | None]:
  """The camera's part of the screen and the panel's (None without the panel)"""
  if not shown or rect.width <= 2 * PANEL_WIDTH:
    return rect, None
  return (rl.Rectangle(rect.x, rect.y, rect.width - PANEL_WIDTH, rect.height),
          rl.Rectangle(rect.x + rect.width - PANEL_WIDTH, rect.y, PANEL_WIDTH, rect.height))


def arrow_points(modifier: str) -> list[tuple[float, float]]:
  """The maneuver arrow's polyline around its center (the comma four's shape): straight, or bent left / right"""
  flip = -1 if 'left' in modifier else 1
  if modifier in ('straight', ''):
    return [(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
  return [(-flip*9, 14), (-flip*9, -4), (-flip*2, -9), (flip*9, -9), (flip*3, -15), (flip*9, -9), (flip*3, -3)]


def map_target(area: rl.Rectangle) -> rl.Rectangle:
  """The map frame scaled into a square as wide as it fits, at the bottom of the area"""
  side = min(area.width, area.height)
  return rl.Rectangle(area.x + (area.width - side) / 2, area.y + area.height - side, side, side)


class TopNavigationPanel(Widget):
  def __init__(self):
    super().__init__()
    self._client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    self._last_connect = 0.0
    self._frame_time = 0.0
    self._texture = None
    # Mapbox's road names: Chinese ones aren't in the UI's fonts (made with the translations' characters): a font with
    # the name's characters, as mapd's road name (top_hud.py)
    self._road_font = RuntimeFont("OpFont-SemiBold.otf")
    self._remaining_label = UnifiedLabel('', 44, FontWeight.BOLD, rl.WHITE, scroll=True)

  def _update_state(self):
    if not self._client.is_connected():
      if rl.get_time() - self._last_connect < CONNECTION_RETRY_INTERVAL:
        return
      self._last_connect = rl.get_time()
      if not self._client.connect(False) or not self._client.num_buffers:
        return
      self._unload_texture()
      self._texture = rl.load_texture_from_image(rl.Image(None, SIZE, SIZE, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
      rl.set_texture_filter(self._texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    frame = self._client.recv(timeout_ms=0)
    if frame is not None and self._texture is not None:
      gray = np.frombuffer(frame.data, dtype=np.uint8, count=SIZE * SIZE)
      rl.update_texture(self._texture, MAP_COLORS[gray])
      # without a usable map, mapsd publishes black frames with a zero timestamp
      self._frame_time = rl.get_time() if self._client.timestamp_sof else 0.0

  @property
  def routing(self) -> bool:
    return ui_state.sm.valid['navInstruction'] and ui_state.sm.alive['navInstruction']

  @property
  def map_ready(self) -> bool:
    return self._texture is not None and 0 <= rl.get_time() - self._frame_time < STALE_SECONDS

  def _draw_arrow(self, x: float, y: float, modifier: str):
    points = [rl.Vector2(x + ARROW_SCALE * px, y + ARROW_SCALE * py) for px, py in arrow_points(modifier)]
    for a, b in itertools.pairwise(points):
      rl.draw_line_ex(a, b, 16, ACCENT)
    for point in points:
      rl.draw_circle_v(point, 8, ACCENT)

  def _draw_road(self, text: str, area: rl.Rectangle):
    if not text:
      return
    fallback = gui_app.font(FontWeight.SEMI_BOLD)
    font = fallback if text.isascii() else self._road_font.get(text, fallback)
    text = ellipsize(text, area.width, lambda t: measure_text_cached(font, t, ROAD_SIZE).x)
    rl.draw_text_ex(font, text, rl.Vector2(area.x, area.y), ROAD_SIZE, 0, rl.WHITE)

  def _draw_status(self, area: rl.Rectangle):
    """What the map is waiting for, in its place"""
    statuses = ((GPS_TEXT, latest_gps_source(ui_state.sm) is not None), (ROUTE_TEXT, self.routing), (MAP_TEXT, self.map_ready))
    for i, (name, ok) in enumerate(statuses):
      gui_label(rl.Rectangle(area.x + 16, area.y + 20 + i * 56, area.width - 32, 50), f'{tr(name)}: {tr(YES_TEXT if ok else NO_TEXT)}', 40,
                ACCENT if ok else MUTED, FontWeight.MEDIUM, alignment_vertical=TextAlignmentVertical.TOP)

  def _render(self, rect: rl.Rectangle):
    rl.draw_rectangle_rec(rect, BACKGROUND)
    x, y, width = rect.x + PADDING, rect.y + PADDING, rect.width - 2 * PADDING
    instruction = ui_state.sm['navInstruction']
    if self.routing:
      self._draw_arrow(x + 60, y + 60, instruction.maneuverModifier)
      gui_label(rl.Rectangle(x + 140, y + 10, width - 140, 100), format_distance(max(0, instruction.maneuverDistance)), 84, rl.WHITE,
                FontWeight.BOLD, alignment_vertical=TextAlignmentVertical.TOP)
      self._draw_road(instruction.maneuverPrimaryText or instruction.maneuverSecondaryText, rl.Rectangle(x, y + 140, width, 60))
    else:
      gui_label(rl.Rectangle(x, y + 30, width, 60), tr(WAITING_TEXT), 50, rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)

    area = rl.Rectangle(x, rect.y + HEADER_HEIGHT, width, rect.height - HEADER_HEIGHT - FOOTER_HEIGHT)
    rl.draw_rectangle_rec(area, rl.BLACK)
    if self._texture is not None and self.map_ready:
      rl.draw_texture_pro(self._texture, rl.Rectangle(0, 0, SIZE, SIZE), map_target(area), rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      self._draw_status(area)

    if self.routing:
      minutes = max(1, round(max(0, instruction.timeRemaining) / 60))
      self._remaining_label.set_text(tr(REMAINING_TEXT).format(minutes=minutes, distance=format_distance(max(0, instruction.distanceRemaining))))
      self._remaining_label.render(rl.Rectangle(x, rect.y + rect.height - FOOTER_HEIGHT + 18, width, 56))

  def _unload_texture(self):
    if self._texture:
      rl.unload_texture(self._texture)
      self._texture = None

  def close(self):
    self._unload_texture()
