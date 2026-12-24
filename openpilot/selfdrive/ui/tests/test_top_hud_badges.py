"""TOP: the V-TSC / M-TSC badges right of the current speed, clear of the speed limit sign, the speed and the top-right
button, with or without the navigation panel (it narrows the camera's part: left of the speed they ran into the sign)"""
import math
from types import SimpleNamespace
from typing import Any, cast
import unittest
from unittest import mock

import raylib_nb as rl
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
from openpilot.selfdrive.ui.onroad import augmented_road_view as arv
from openpilot.selfdrive.ui.onroad import top_hud
from openpilot.selfdrive.ui.onroad.top_hud import SCC_BADGE_ORDERS, SCC_BADGE_WIDTH, scc_badge_rect
from openpilot.selfdrive.ui.onroad.top_navigation import split_rect

SCREEN = rl.Rectangle(0, 0, 2160, 1080)  # comma 3/3X
BORDER = 30  # augmented_road_view's UI_BORDER_SIZE
SPEED_HALF = 0.7 * 176 * 3 / 2  # three digits at the current speed's 176 px, wider than Inter Bold's (measured at runtime)
BADGE_HEIGHT = 52  # 42 px text + 10


def overlap(a: rl.Rectangle, b: rl.Rectangle) -> bool:
  return a.x < b.x + b.width and b.x < a.x + a.width and a.y < b.y + b.height and b.y < a.y + a.height


class TestSccBadges(unittest.TestCase):
  def test_clear_of_the_rest(self):
    for shown in (False, True):
      camera, panel = split_rect(SCREEN, shown)
      assert (panel is not None) == shown
      hud = rl.Rectangle(camera.x + BORDER, camera.y + BORDER, camera.width - 2 * BORDER, camera.height - 2 * BORDER)
      center = hud.x + hud.width / 2
      for metric in (True, False):  # top_hud._sign_rect
        sign = rl.Rectangle(hud.x + (280 if metric else 272), hud.y + 45, 200 if metric else 172, 204)
        button_x = hud.x + hud.width - UI_CONFIG.border_size - UI_CONFIG.button_size
        road_name_bottom = hud.y - 4 + 60
        badges = [scc_badge_rect(hud, SPEED_HALF, y, BADGE_HEIGHT) for y in SCC_BADGE_ORDERS]  # V-, M-, N-TSC
        for badge in badges:
          assert badge.width == SCC_BADGE_WIDTH
          assert not overlap(badge, sign), (shown, metric)
          assert badge.x > center + SPEED_HALF  # right of three digits of speed
          assert badge.x + badge.width < button_x  # left of the top-right button
          assert badge.y > road_name_bottom  # under the road name
        assert all(not overlap(a, b) for i, a in enumerate(badges) for b in badges[i + 1:])
        unit = rl.Rectangle(center - 90, 290 - 40, 180, 80)  # the speed's unit under its digits (hud_renderer)
        assert not any(overlap(b, unit) for b in badges)
        assert badges[2].y + badges[2].height < hud.y + 350  # above the turn signals
    # the same spot beside the speed with and without the panel (raylib's floats are 32 bits: not exactly)
    a = scc_badge_rect(rl.Rectangle(0, 0, 2000, 1000), SPEED_HALF, -70, BADGE_HEIGHT)
    b = scc_badge_rect(rl.Rectangle(0, 0, 1400, 1000), SPEED_HALF, -70, BADGE_HEIGHT)
    assert math.isclose(a.x - 1000, b.x - 700, abs_tol=0.01) and math.isclose(a.y, b.y, abs_tol=0.01)


  def test_which_badges(self):
    # TOP: N-TSC with V-TSC and M-TSC, V-, M-, N- from the top whichever are shown, as on C4 (with V-TSC off, N-TSC was
    # over M-TSC); blinking while it slows down
    assert list(SCC_BADGE_ORDERS) == sorted(SCC_BADGE_ORDERS)
    drawn = []
    hud = SimpleNamespace(_scc_vision_frame=0, _scc_map_frame=0, _scc_nav_frame=0, _pulse=lambda frame: frame % 2 == 0,
                          _draw_scc_badge=lambda rect, y, text: drawn.append((text, y)))
    vars(hud).update(scc_vision_enabled=False, scc_vision_active=False, scc_map_enabled=False, scc_map_active=False,
                     scc_nav_enabled=True, scc_nav_active=False)
    top_hud.TopHudRenderer._draw_scc_badges(cast(top_hud.TopHudRenderer, hud), SCREEN)
    assert drawn == [("N-TSC", SCC_BADGE_ORDERS[0])]  # alone: the first spot
    drawn.clear()
    hud.scc_map_enabled = True
    top_hud.TopHudRenderer._draw_scc_badges(cast(top_hud.TopHudRenderer, hud), SCREEN)
    assert drawn == [("M-TSC", SCC_BADGE_ORDERS[0]), ("N-TSC", SCC_BADGE_ORDERS[1])]
    drawn.clear()
    hud.scc_vision_enabled = True
    top_hud.TopHudRenderer._draw_scc_badges(cast(top_hud.TopHudRenderer, hud), SCREEN)
    assert drawn == [("V-TSC", SCC_BADGE_ORDERS[0]), ("M-TSC", SCC_BADGE_ORDERS[1]), ("N-TSC", SCC_BADGE_ORDERS[2])]
    hud.scc_nav_active = True
    shown = []
    for _ in range(4):
      drawn.clear()
      top_hud.TopHudRenderer._draw_scc_badges(cast(top_hud.TopHudRenderer, hud), SCREEN)
      shown.append(any(text == "N-TSC" for text, _ in drawn))
    assert shown == [True, False, True, False]  # blinking


class TestAccelPersonality(unittest.TestCase):
  def _draw(self, rect, rhd, name="eco"):
    hud = SimpleNamespace(right_hand_dm=rhd, accel_personality_name=lambda: name)
    hud._personality_center = lambda r: top_hud.TopHudRenderer._personality_center(cast(top_hud.TopHudRenderer, hud), r)
    app = mock.Mock(texture=mock.Mock(return_value=SimpleNamespace(width=194, height=128)))
    with mock.patch.object(top_hud, "gui_app", app), mock.patch.object(top_hud.rl, "draw_texture_v") as draw:
      top_hud.TopHudRenderer._draw_accel_personality(cast(top_hud.TopHudRenderer, hud), rect)
    if not draw.called:
      return None
    assert app.texture.call_args.args == (f"icons/accel_{name}.png",)
    pos = draw.call_args.args[1]
    assert (hud._accel_box.x, hud._accel_box.y, hud._accel_box.width, hud._accel_box.height) == (pos.x, pos.y, 194, 128)  # what a tap goes by
    return rl.Rectangle(pos.x, pos.y, 194, 128), hud._personality_center(rect)

  def test_beside_the_driving_personality(self):
    for shown in (False, True):
      camera, _ = split_rect(SCREEN, shown)
      hud = rl.Rectangle(camera.x + BORDER, camera.y + BORDER, camera.width - 2 * BORDER, camera.height - 2 * BORDER)
      for rhd in (False, True):
        drawn = self._draw(hud, rhd)
        assert drawn is not None
        gauge, center = drawn
        distance = rl.Rectangle(center.x - 188 / 2, center.y - 122 / 2, 188, 122)
        assert gauge.y + gauge.height == distance.y + distance.height and gauge.x + gauge.width + top_hud.ACCEL_GAP == distance.x, (shown, rhd)
        face = 30 + 192  # driver_state.py: the driver monitoring icon in the corner on the driver's side, both icons beside it
        assert distance.x + distance.width <= hud.x + hud.width - (face if rhd else 0), (shown, rhd)
        assert gauge.x > hud.x + (0 if rhd else face), (shown, rhd)
        assert gauge.y > hud.y + hud.height / 2 + 142 / 2 and gauge.y + gauge.height < hud.y + hud.height, (shown, rhd)  # under the turn signals

  def test_none(self):
    assert self._draw(SCREEN, False, None) is None

  def test_tap(self):
    # before the map's double tap, whose right third it is on, and before the bottom left corner and the sidebar
    view = cast(Any, arv.AugmentedRoadView.__new__(arv.AugmentedRoadView))
    for button, on_map, gauge, taken in ((False, False, True, 0), (False, False, False, 3), (True, False, True, None), (False, True, True, None)):
      hud = mock.Mock(user_interacting=lambda button=button: button, tap_accel_personality=mock.Mock(return_value=gauge))
      after = mock.Mock(return_value=False)
      view.__dict__.update(_hud_renderer=hud, _navigation=mock.Mock(road_level=mock.Mock(tap=lambda pos, on_map=on_map: on_map)),
                           _handle_map_tap=after, _handle_top_tap=after, _click_callback=after)
      view._handle_mouse_press(SimpleNamespace(x=1700, y=950))
      assert hud.tap_accel_personality.called == (taken is not None) and after.call_count == (taken or 0), (button, on_map, gauge)
    assert 2 * arv.ACCEL_TAP_MARGIN <= top_hud.ACCEL_GAP  # not on the driving personality's icon


if __name__ == "__main__":
  unittest.main()
