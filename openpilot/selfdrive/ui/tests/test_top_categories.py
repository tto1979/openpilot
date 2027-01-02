"""TOP: the T.O.P page's categories (top_common.TOP_CATEGORIES): tabs on the comma 3/3X, a page of cards each on the comma four, and
the settings' icons"""
import os
from types import SimpleNamespace
from typing import Any, cast
from unittest import mock

import raylib_nb as rl

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings import top as tici_top
from openpilot.selfdrive.ui.layouts.settings.top_common import BUTTON_ICONS, MAP_ALWAYS_ON_TOGGLE, NAV_DRIVING_TOGGLES, NAVIGATION_TOGGLE, \
  PHONE_SSH, TOP_CATEGORIES, TOP_TOGGLES
from openpilot.selfdrive.ui.mici.layouts.settings import top as mici_top
from openpilot.selfdrive.ui.widgets import top_list
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations
from openpilot.system.ui.widgets import list_view

ICONS = os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "icons")
TOGGLES = (*TOP_TOGGLES, NAVIGATION_TOGGLE, *NAV_DRIVING_TOGGLES, MAP_ALWAYS_ON_TOGGLE)


def offroad_state(offroad=True):
  return SimpleNamespace(engaged=False, alka_active=False, navigation_enabled=False, is_offroad=lambda: offroad)


class TestCategories(OpenpilotTestCase):
  def test_every_setting_once(self):
    # a new setting that isn't in a category isn't on the page
    items = [key for category in TOP_CATEGORIES for key in category.items]
    assert sorted(items) == sorted([param for param, *_ in TOP_TOGGLES] + list(BUTTON_ICONS))

  def test_icons(self):
    # one of its own for each setting, in the repository as it is: an LFS pointer there is a picture of no size, which the UI doesn't start with
    icons = [icon for *_, icon in TOGGLES] + list(BUTTON_ICONS.values())
    assert len(set(icons)) == len(icons)
    for icon in {*icons, *(category.icon for category in TOP_CATEGORIES)}:
      with open(os.path.join(ICONS, icon), "rb") as f:
        assert f.read(8) == b"\x89PNG\r\n\x1a\n", icon


class TestTabs(OpenpilotTestCase):
  RECT = rl.Rectangle(550, 25, 1560, top_list.TABS_HEIGHT)

  def tabs(self, names):
    opened = [0]
    tabs = top_list.CategoryTabs([(lambda n=n: n, rl.WHITE) for n in names], lambda: opened[0], lambda i: opened.__setitem__(0, i))
    tabs.set_rect(self.RECT)
    return tabs, opened

  def setUp(self):
    super().setUp()
    self.enterContext(mock.patch.multiple(top_list, gui_app=mock.MagicMock(),  # as wide as its characters
                                          measure_text_cached=lambda font, text, size: rl.Vector2(len(text) * size / 2, size)))

  def test_all_of_them_on_the_screen(self):
    for names, least in ((["a", "bb", "ccc"], top_list.TABS_TEXT), (["Lane / Steering"] * 7, top_list.TABS_TEXT_LEAST)):
      size, parts = self.tabs(names)[0]._parts(self.RECT)
      assert top_list.TABS_TEXT_LEAST <= size <= top_list.TABS_TEXT and size >= least, size
      assert [name for name, _ in parts] == names
      rects = [tab for _, tab in parts]
      assert rects[0].x == self.RECT.x and abs(rects[-1].x + rects[-1].width - self.RECT.x - self.RECT.width) < 0.1
      for (name, tab), after in zip(parts, rects[1:], strict=False):
        assert abs(tab.x + tab.width + top_list.TABS_GAP - after.x) < 0.1
        assert tab.width >= len(name) * size / 2 + 2 * top_list.TABS_PADDING - 0.1

  def test_tap(self):
    tabs, opened = self.tabs(["a", "b", "c"])
    middles = [MousePos(tab.x + tab.width / 2, tab.y + 10) for _, tab in tabs._parts(self.RECT)[1]]
    tabs._handle_mouse_press(middles[2])
    tabs._handle_mouse_release(middles[2])
    assert opened == [2]
    # slid to another one, or started beside them (between two): nothing
    tabs._handle_mouse_press(middles[1])
    tabs._handle_mouse_release(middles[0])
    assert opened == [2]
    first = tabs._parts(self.RECT)[1][0][1]
    between = MousePos(first.x + first.width + top_list.TABS_GAP / 2, first.y + 10)
    tabs._handle_mouse_press(between)
    tabs._handle_mouse_release(between)
    assert opened == [2]


class TestCommaThree(OpenpilotTestCase):
  def page(self):
    def item(title, *args, **kwargs):
      row = mock.MagicMock(title=title(), indent=0)
      row.set_visible.side_effect = lambda there: setattr(row, "there", there)
      return row
    shown = mock.Mock()
    with mock.patch.multiple(tici_top, toggle_item=item, button_item=item, percent_slider_item=item, Params=mock.MagicMock(), tr=lambda t: t,
                             ui_state=offroad_state(), Scroller=lambda items, **kw: SimpleNamespace(items=items, show_event=shown)):
      page = tici_top.TopLayout()
    return page, cast(Any, page._scroller).items, shown

  def test_a_tab_has_its_settings(self):
    page, items, shown = self.page()
    titles = {param: title for param, title, *_ in TOP_TOGGLES}
    for i, category in enumerate(TOP_CATEGORIES):
      page._open_category(i)
      assert shown.call_count == i + 1  # from its top, the descriptions closed
      there = [row.title for row in items if row.there()]
      assert [titles[key] for key in category.items if key in titles] == [title for title in there if title in titles.values()], category.name

  def test_still_there_after_its_description_was_open(self):
    # a tab's descriptions are closed when another one is opened: its settings had no height after that, and weren't on the page any more
    with mock.patch.multiple(gui_app, texture=mock.MagicMock(), font=mock.MagicMock()), \
         mock.patch.multiple(list_view, HtmlRenderer=lambda **kw: mock.MagicMock(get_total_height=lambda width: 300),
                             measure_text_cached=lambda font, text, size: rl.Vector2(len(text) * size / 2, size)), \
         mock.patch.object(tici_top, "ui_state", offroad_state()):
      page = tici_top.TopLayout()
      page.show_event()
      page._update_state()  # the driving model's texts
      for param in ("dp_dev_opview", "fleetmanager", "CurveSpeedLearning"):  # the options of these too
        page._toggles[param].action_item.set_state(True)
      tried = []
      for i in range(len(TOP_CATEGORIES)):
        page._open_category(i)
        for item in [cast(list_view.ListItem, item) for item in page._scroller._items if item.is_visible]:
          item.set_rect(rl.Rectangle(0, 0, 1560, item.rect.height))
          item._handle_mouse_release(MousePos(200, 85))  # its title
          assert item.description_visible and item.rect.height > list_view.ITEM_BASE_HEIGHT, item.title
          page._open_category((i + 1) % len(TOP_CATEGORIES))
          page._open_category(i)
          assert item.is_visible and not item.description_visible and item.rect.height == list_view.ITEM_BASE_HEIGHT, item.title
          tried.append(item.title)
      assert len(tried) == len(set(tried)) == sum(len(category.items) for category in TOP_CATEGORIES) - 1  # without the phones: none may

      # an option's, when the page is opened while its setting is off
      option, setting = page._toggles["OpviewStreamPairing"], page._toggles["dp_dev_opview"]
      option._handle_mouse_release(MousePos(200, 85))
      assert option.description_visible
      setting.action_item.set_state(False)
      page._scroller.show_event()
      setting.action_item.set_state(True)
      assert option.is_visible and option.rect.height == list_view.ITEM_BASE_HEIGHT

  def test_ssh_request_on_every_tab(self):
    # the topview app says it's at the top of the page: whichever tab is open. Allowed, it's in its category only
    page, items, _ = self.page()
    ssh = cast(Any, page._phone_ssh)
    phone = next(i for i, category in enumerate(TOP_CATEGORIES) if PHONE_SSH in category.items)
    for request, phones in ((None, []), ({"name": "Pixel"}, []), ({"name": "Pixel"}, ["iPhone"]), (None, ["iPhone"])):
      ssh.request, ssh.phones = request, phones
      for i in range(len(TOP_CATEGORIES)):
        page._open_category(i)
        titles = [row.title for row in items if row.there()]
        assert titles.count("SSH from the Phone") == (request is not None or (bool(phones) and i == phone)), (request, phones, i)
        assert (titles[0] == "SSH from the Phone") == (request is not None)


class TestCommaFour(OpenpilotTestCase):
  def test_cards_open_the_categories(self):
    opened = mock.Mock()
    cards: dict[str, Any] = {}

    def button(title, *args, **kwargs):
      cards[title] = card = mock.MagicMock()
      return card

    made = []

    def init(self):
      made.append(self)
      self._scroller = mock.MagicMock()
    with mock.patch.multiple(mici_top, BigParamControl=mock.MagicMock(), BigButton=button, VolumeButton=mock.MagicMock(), Params=mock.MagicMock(),
                             gui_app=mock.MagicMock(push_widget=opened), ui_state=offroad_state(), tr=lambda t: t), \
         mock.patch.object(mici_top.NavScroller, "__init__", init), mock.patch.object(mici_top.TopLayoutMici, "_car_value", lambda self: ""):
      page = mici_top.TopLayoutMici()
      assert made == [page, *page._categories]
      for i, category in enumerate(TOP_CATEGORIES):
        cards[mici_top.CARD_NAMES.get(category.name, category.name)].set_click_callback.call_args.args[0]()
        assert opened.call_args.args == (page._categories[i],), category.name

  def test_names_stay_clear_of_the_icon(self):
    # a card's name is at its bottom, in up to two lines: the first of two is as high as the icon at its right. Chinese breaks after any
    # character, where the line is full (English at a space, before the icon)
    font_size, icon_left, label_left = 48, 402 - 30 - 64, 40  # BigButton's
    for language in ("zh-CHT", "zh-CHS"):
      texts, _ = load_translations(TRANSLATIONS_DIR.joinpath(f"app_{language}.po"))
      for category in TOP_CATEGORIES:
        name = mici_top.CARD_NAMES.get(category.name, category.name)
        lines = (texts[name]).split("\n")
        widths = [sum(font_size * (1 if ord(c) > 0x2E80 else 0.3 if c in " /" else 0.65) for c in line) for line in lines]
        assert len(lines) <= 2 and widths[-1] <= 402 - 2 * label_left, (language, name)  # not wrapped somewhere else
        assert len(lines) == 1 or label_left + widths[0] < icon_left, (language, name)

  def test_icons(self):
    # the buttons' own, as on the comma 3/3X: toggles have their switch there
    textures = mock.Mock()
    with mock.patch.multiple(mici_top, BigParamControl=mock.MagicMock(), BigButton=mock.MagicMock(), VolumeButton=mock.MagicMock(),
                             Params=mock.MagicMock(), gui_app=mock.MagicMock(texture=textures), ui_state=offroad_state(), tr=lambda t: t), \
         mock.patch.object(mici_top.NavScroller, "__init__", lambda self: setattr(self, "_scroller", mock.MagicMock())), \
         mock.patch.object(mici_top.TopLayoutMici, "_car_value", lambda self: ""):
      page = mici_top.TopLayoutMici()
      loaded = {call.args[0] for call in textures.call_args_list}
      assert {f"icons/{icon}" for icon in BUTTON_ICONS.values()} <= loaded
      # how to go back to automatic detection, in the words of its picker here
      description = cast(Any, mici_top.BigButton).call_args_list[0].kwargs["description"]
      assert page._car_btn is not None and "[auto detect]" in description and "Not selected" not in description

  def test_long_press_says_what_it_does(self):
    # every setting's description, which the comma 3/3X has under its title
    shown = mock.Mock()
    with mock.patch.multiple(mici_top, BigParamControl=mock.MagicMock(), BigButton=mock.MagicMock(side_effect=lambda *a, **kw: mock.MagicMock()),
                             VolumeButton=mock.MagicMock(), Params=mock.MagicMock(), SettingDescriptionDialog=shown,
                             gui_app=mock.MagicMock(texture=lambda path, *size: path), ui_state=offroad_state(), tr=lambda t: t,
                             driving_model_texts=lambda params: ("", "", "the driving model's now")), \
         mock.patch.object(mici_top.NavScroller, "__init__", lambda self: setattr(self, "_scroller", mock.MagicMock())), \
         mock.patch.object(mici_top.TopLayoutMici, "_car_value", lambda self: ""):
      page = cast(Any, mici_top.TopLayoutMici())
      cards = {call.args[1]: call.kwargs for call in cast(Any, mici_top.BigParamControl).call_args_list}
      assert {param: (kw["description"], kw["description_icon"]) for param, kw in cards.items()} == \
        {param: (desc, f"icons/{icon}") for param, _, desc, icon in TOP_TOGGLES} and all(kw["description"] for kw in cards.values())
      assert all(call.kwargs.get("description") for call in cast(Any, mici_top.BigButton).call_args_list if call.args[0] in
                 ("car model", "pairing code", "learned turn speeds"))
      # these change: as they are when it's pressed. The phone's whole name, its card has room for less
      page._model_btn.set_long_press_callback.call_args.args[0]()
      assert shown.call_args.args == ("driving model", "the driving model's now", "icons/top/driving_model.png")
      for button in (page._ssh_request_btn, page._phone_ssh_btn):
        page._phone_ssh.request, page._phone_ssh.phones = None, ["a phone with a long name"]
        button.set_long_press_callback.call_args.args[0]()
        assert "a phone with a long name" in shown.call_args.args[1]

  def test_chinese_titles_break_where_they_should(self):
    # a title is broken by its translation, not where the card is full ("科技執" / "法提示"): BigButton's 48 px in 402 - 2 * 40
    titles = {*mici_top.MICI_TITLES.values(), "car model", "driving model", "alert volume", "pairing code", "learned turn speeds", "red lights and other fines"}
    for language in ("zh-CHT", "zh-CHS"):
      texts, _ = load_translations(TRANSLATIONS_DIR.joinpath(f"app_{language}.po"))
      for title in titles:
        lines = texts[title].split("\n")
        assert len(lines) <= 2, (language, title)
        for line in lines:
          assert sum(45 if ord(c) > 0x2E80 else 15 if c in " /" else 31 for c in line) <= 402 - 2 * 40, (language, line)

  def test_a_category_keeps_the_cards_up_to_date(self):
    # the T.O.P page isn't always drawn under it: the phones' requests, the driving model, the car list, and the values
    page = mock.Mock()
    layout = object.__new__(mici_top.CategoryLayoutMici)
    layout._page = page
    with mock.patch.object(mici_top.NavScroller, "show_event", lambda self: None), \
         mock.patch.object(mici_top.NavScroller, "_update_state", lambda self: None):
      layout.show_event()
      assert page.refresh.call_count == 1
      layout._update_state()
      assert page.update_cards.call_count == 1
