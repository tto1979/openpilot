"""TOP: the V-TSC / M-TSC badges right of the current speed, clear of the speed limit sign, the speed and the top-right
button, with or without the navigation panel (it narrows the camera's part: left of the speed they ran into the sign)"""
import math
import unittest

import raylib_nb as rl
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
from openpilot.selfdrive.ui.onroad.top_hud import SCC_BADGE_WIDTH, scc_badge_rect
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
        badges = [scc_badge_rect(hud, SPEED_HALF, y, BADGE_HEIGHT) for y in (-70, -150)]
        for badge in badges:
          assert badge.width == SCC_BADGE_WIDTH
          assert not overlap(badge, sign), (shown, metric)
          assert badge.x > center + SPEED_HALF  # right of three digits of speed
          assert badge.x + badge.width < button_x  # left of the top-right button
          assert badge.y > road_name_bottom  # under the road name
        assert not overlap(*badges)
    # the same spot beside the speed with and without the panel (raylib's floats are 32 bits: not exactly)
    a = scc_badge_rect(rl.Rectangle(0, 0, 2000, 1000), SPEED_HALF, -70, BADGE_HEIGHT)
    b = scc_badge_rect(rl.Rectangle(0, 0, 1400, 1000), SPEED_HALF, -70, BADGE_HEIGHT)
    assert math.isclose(a.x - 1000, b.x - 700, abs_tol=0.01) and math.isclose(a.y, b.y, abs_tol=0.01)


if __name__ == "__main__":
  unittest.main()
