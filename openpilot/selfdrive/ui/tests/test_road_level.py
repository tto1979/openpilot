"""TOP: 高架 / 平面 on the driving screen's map (selfdrive/ui/onroad/road_level.py)"""
from types import SimpleNamespace
from typing import Any, cast
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.mici.onroad import augmented_road_view as mici_view
from openpilot.selfdrive.ui.onroad import augmented_road_view as view
from openpilot.selfdrive.ui.onroad import road_level as rlv
from openpilot.selfdrive.ui.onroad.road_level import CHOSEN, TAKEN, RoadLevelSwitch
from openpilot.top.mapd.road_level import ELEVATED, SURFACE

AREA = rl.Rectangle(1564, 230, 572, 760)


class FakeSM(dict):
  def __init__(self, level="none", chosen=False, alive=True, frame=5):
    super().__init__(liveMapDataTOP=SimpleNamespace(roadLevel=level, roadLevelChosen=chosen))
    self.alive, self.recv_frame = {"liveMapDataTOP": alive}, {"liveMapDataTOP": frame}


def at(x, y):
  return cast(Any, SimpleNamespace(x=x, y=y))


class TestRoadLevelSwitch(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.switch = RoadLevelSwitch(width=170, height=92, margin=18, font_size=48)
    self.state = SimpleNamespace(sm=FakeSM(), params=object())
    self.clock = 100.
    self.rounded, self.label, self.choose = mock.Mock(), mock.Mock(), mock.Mock()
    for target, name, value in ((rlv, "ui_state", self.state), (rlv, "gui_label", self.label), (rlv, "choose", self.choose),
                                (rlv.rl, "draw_rectangle_rounded", self.rounded), (rlv, "tr", lambda t: t),
                                (rlv.time, "monotonic", lambda: self.clock), (rlv.gui_app, "font", lambda weight: None),
                                (rlv, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=size * 0.6 * len(text)))):
      patch = mock.patch.object(target, name, value)
      patch.start()
      self.addCleanup(patch.stop)

  def _draw(self, sm, area=AREA):
    """(the box lit, its color), None if it isn't drawn"""
    self.state.sm = sm
    self.rounded.reset_mock()
    self.label.reset_mock()
    self.switch.draw(area)
    if not self.label.called:
      assert not self.rounded.called
      return None
    texts = [c.args[1] for c in self.label.call_args_list]
    assert texts == ["Elevated", "Surface"]
    lit = [c.args for c in self.rounded.call_args_list[1:]]
    if not lit:
      return "", None
    (box, *_, color), = lit
    middle = box.y + box.height / 2
    return next(t for t, c in zip(texts, self.label.call_args_list, strict=True)
                if c.args[0].y < middle < c.args[0].y + c.args[0].height), color

  def test_only_where_there_are_two(self):
    assert self._draw(FakeSM()) is None
    assert self._draw(FakeSM("elevated")) == ("Elevated", TAKEN)
    assert self._draw(FakeSM("surface")) == ("Surface", TAKEN)
    assert self._draw(FakeSM("surface", True)) == ("Surface", CHOSEN)
    assert self._draw(FakeSM("either")) == ("", None)  # not known which: neither lit
    assert self._draw(FakeSM("elevated", alive=False)) is None and self._draw(FakeSM("elevated", frame=0)) is None

  def test_place(self):
    # the higher road's box over the lower one's, in the map's bottom left corner, clear of the car in its middle
    self._draw(FakeSM("surface"))
    high, low = (c.args[0] for c in self.label.call_args_list)
    assert (high.x, high.width) == (low.x, low.width) == (AREA.x + 18, 170) and high.y + high.height == low.y
    assert low.y + low.height == AREA.y + AREA.height - 18 and high.x + high.width < AREA.x + AREA.width / 2 - 40

  def test_text_fits(self):
    self._draw(FakeSM("surface"))
    for call in self.label.call_args_list:
      assert call.args[2] * 0.6 * len(call.args[1]) <= 170 - 2 * 18

  def test_tap(self):
    assert not self.switch.tap(at(AREA.x + 30, 900))  # not drawn yet
    self._draw(FakeSM("surface"))
    high, low = (c.args[0] for c in self.label.call_args_list)
    for pos in (at(high.x - 1, high.y + 5), at(high.x + high.width, high.y + 5), at(high.x + 5, high.y - 1), at(low.x + 5, low.y + low.height)):
      assert not self.switch.tap(pos)
    assert not self.choose.called
    assert self.switch.tap(at(high.x + 5, high.y + 5))
    self.choose.assert_called_once_with(self.state.params, ELEVATED)
    # shown at once, until mapd has it
    assert self._draw(FakeSM("surface")) == ("Elevated", CHOSEN)
    assert self._draw(FakeSM("elevated", True)) == ("Elevated", CHOSEN)
    assert self._draw(FakeSM("surface")) == ("Surface", TAKEN)
    assert self.switch.tap(at(low.x + 5, low.y + 5)) and self.choose.call_args.args[1] == SURFACE

  def test_not_taken(self):
    # mapd didn't take it: mapd's again after a moment, and gone with the other road
    self._draw(FakeSM("surface"))
    high = self.label.call_args_list[0].args[0]
    self.switch.tap(at(high.x, high.y))
    self.clock += rlv.TAKE_S - 0.1
    assert self._draw(FakeSM("either")) == ("Elevated", CHOSEN)
    self.clock += 0.2
    assert self._draw(FakeSM("surface")) == ("Surface", TAKEN)
    self.switch.tap(at(high.x, high.y))
    assert self._draw(FakeSM()) is None and self._draw(FakeSM("surface")) == ("Surface", TAKEN)

  def test_hidden(self):
    self._draw(FakeSM("surface"))
    high = self.label.call_args_list[0].args[0]
    self.switch.hide()
    assert not self.switch.tap(at(high.x + 5, high.y + 5))
    self._draw(FakeSM("surface"))
    self._draw(FakeSM())
    assert not self.switch.tap(at(high.x + 5, high.y + 5)) and not self.choose.called


class TestTaps(OpenpilotTestCase):
  def test_c3(self):
    # a tap on it is no tap on the map (a double tap hides that) nor the sidebar's
    level = mock.Mock(tap=mock.Mock(return_value=True))
    road_view = cast(Any, SimpleNamespace(_hud_renderer=mock.Mock(user_interacting=lambda: False), _navigation=SimpleNamespace(road_level=level),
                                          _handle_map_tap=mock.Mock(return_value=False), _handle_top_tap=mock.Mock(return_value=False),
                                          _click_callback=mock.Mock()))
    view.AugmentedRoadView._handle_mouse_press(road_view, at(1, 1))
    assert not road_view._handle_map_tap.called and not road_view._click_callback.called
    level.tap.return_value = False
    view.AugmentedRoadView._handle_mouse_press(road_view, at(1, 1))
    assert road_view._handle_map_tap.called and road_view._click_callback.called

  def test_c4(self):
    # nor the way home
    level = mock.Mock(tap=mock.Mock(return_value=True))
    interacting = mock.Mock(return_value=True)
    road_view = cast(Any, mock.Mock(spec=mici_view.AugmentedRoadView, _navigation=SimpleNamespace(road_level=level),
                                    _bookmark_icon=SimpleNamespace(interacting=interacting)))
    mici_view.AugmentedRoadView._handle_mouse_release(road_view, at(1, 1))
    assert level.tap.called and not interacting.called
    level.tap.return_value = False
    mici_view.AugmentedRoadView._handle_mouse_release(road_view, at(1, 1))
    assert interacting.called
