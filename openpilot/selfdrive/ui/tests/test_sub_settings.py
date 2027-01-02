"""TOP: an option of another setting (Learn Turn Speeds', the local file server's, opview's) is only there while that one is on"""
from types import SimpleNamespace
from typing import Any, cast
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings import top as tici_top
from openpilot.selfdrive.ui.layouts.settings.top_common import SUB_SETTINGS, TOP_CATEGORIES, TOP_TOGGLES
from openpilot.selfdrive.ui.lib.sound_volume import ALERTS
from openpilot.selfdrive.ui.mici.layouts.settings import top as mici_top

PARENTS = ("CurveSpeedLearning", "fleetmanager", "dp_dev_opview")


class Item:
  """a row or a card: its param (or title), on or off as it's shown, there or not"""
  def __init__(self, name, on=False):
    self.name, self._checked, self.value, self.click, self.there = name, on, "", None, True
    self.icon, self.indent = "", 0
    self.action_item = SimpleNamespace(get_state=lambda: self._checked, set_state=self.set_checked, set_enabled=lambda e: None)

  def set_checked(self, on):
    self._checked = on

  def set_value(self, value):
    self.value = value

  def set_click_callback(self, callback):
    self.click = callback

  def set_long_press_callback(self, callback):
    pass

  def set_visible(self, visible):
    self.there = visible

  def set_icon(self, icon):
    self.icon = icon

  def set_enabled(self, enabled):
    pass

  def is_visible(self):
    return self.there() if callable(self.there) else self.there


class TestSubSettings(OpenpilotTestCase):
  def test_right_after_their_setting(self):
    # what appears is next to what was turned on
    items = [key for category in TOP_CATEGORIES for key in category.items]
    assert set(SUB_SETTINGS.values()) == set(PARENTS)
    for sub, parent in SUB_SETTINGS.items():
      assert items.index(sub) == items.index(parent) + 1

  def _check(self, shown, parents, code, curve, fixed):
    """shown(): the names there now, all categories. code / curve: the pairing code's and the learned speeds' button. fixed: what's
    always there, in its order"""
    options = {"CurveSpeedLearning": curve, "fleetmanager": "FleetManagerPairing", "dp_dev_opview": "OpviewStreamPairing"}
    for n in range(2 ** len(PARENTS)):
      on = {p for i, p in enumerate(PARENTS) if n >> i & 1}
      for param, item in parents.items():
        item.set_checked(param in on)  # tapped: before it's written
      names = shown()
      for parent, option in options.items():
        assert names.count(option) == (parent in on), (on, parent, names)
        if parent in on:  # the pairing code may be between them, on its card
          assert next(name for name in names[names.index(parent) + 1:] if name != code) == option, (on, parent, names)
      assert names.count(code) == bool(on & {"fleetmanager", "dp_dev_opview"}), on  # the same code: once
      assert [name for name in names if name not in {*options.values(), code}] == fixed, (on, names)

  def test_comma_three(self):
    params = iter([param for param, *_ in TOP_TOGGLES])
    state = SimpleNamespace(engaged=False, alka_active=False, navigation_enabled=False, is_offroad=lambda: True)
    with mock.patch.multiple(tici_top, toggle_item=lambda title, desc, on, **kw: Item(next(params)), button_item=lambda title, *a, **kw: Item(title()),
                             percent_slider_item=lambda title, *a, **kw: Item(ALERTS),
                             Params=mock.MagicMock(), tr=lambda t: t, ui_state=state,
                             Scroller=lambda items, **kw: SimpleNamespace(items=items, show_event=lambda: None)):
      page = tici_top.TopLayout()
    items = cast(Any, page._scroller).items

    def shown():
      names = []
      for i in range(len(TOP_CATEGORIES)):
        page._open_category(i)
        names += [item.name for item in items if item.is_visible()]
      return names
    fixed = {"CarModel": "Car Model", "DrivingModel": "Driving Model"}
    self._check(shown, {p: page._toggles[p] for p in PARENTS}, "Reset Pairing Code", "Learned Turn Speeds",
                [fixed.get(key, key) for category in TOP_CATEGORIES for key in category.items if key not in {*SUB_SETTINGS, "PairingReset", "PhoneSsh"}])
    # an option's row is moved right, the others' not
    assert {item.name for item in items if item.indent} == {"Learned Turn Speeds", "FleetManagerPairing", "OpviewStreamPairing"}

  def test_comma_four(self):
    pages: list[list[Item]] = []  # the T.O.P page's own cards last: the categories' pages are made for it
    state = SimpleNamespace(engaged=False, alka_active=False, navigation_enabled=False, is_offroad=lambda: True)
    scroller = SimpleNamespace(add_widgets=pages.append)
    with mock.patch.multiple(mici_top, BigParamControl=lambda title, param, **kw: Item(param), BigButton=lambda title, *a, **kw: Item(title),
                             VolumeButton=lambda title, param, *a, **kw: Item(param),
                             gui_app=mock.MagicMock(), Params=mock.MagicMock(), tr=lambda t: t, ui_state=state), \
         mock.patch.object(mici_top.NavScroller, "__init__", lambda self: setattr(self, "_scroller", scroller)), \
         mock.patch.object(mici_top.TopLayoutMici, "_car_value", lambda self: ""):
      page = mici_top.TopLayoutMici()
    *categories, own = pages
    assert [card.name for card in own if card.is_visible()] == [mici_top.CARD_NAMES.get(c.name, c.name) for c in TOP_CATEGORIES]
    assert len(categories) == len(TOP_CATEGORIES)
    items = [card for cards in categories for card in cards]
    fixed = {"CarModel": "car model", "DrivingModel": "driving model"}
    self._check(lambda: [i.name for i in items if i.is_visible()], {p: page._toggles[p] for p in PARENTS}, "pairing code", "learned turn speeds",
                [fixed.get(key, key) for category in TOP_CATEGORIES for key in category.items if key not in {*SUB_SETTINGS, "PairingReset", "PhoneSsh"}])
    # the code is right after opview, and tapped makes a new one
    page._show_code("123456")
    names = [i.name for i in items]
    card = items[names.index("dp_dev_opview") + 1]
    assert card.name == "pairing code" and card.value == "123456" and card.click == page._pairing_reset_prompt
