"""TOP: navigation on the navigation maps panel (OSM), first, with the opview pairing code; it turns opview on and keeps
it on, so the T.O.P panel's opview toggle is locked on while navigation is on"""
from types import SimpleNamespace
from typing import cast
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings import osm as tici_osm
from openpilot.selfdrive.ui.layouts.settings import top as tici_top
from openpilot.selfdrive.ui.widgets import footage_dialog


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key))

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)

  def put_bool(self, key, value, block=False):
    self.values[key] = bool(value)

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class Toggle:
  def __init__(self, state=False):
    self.action_item = SimpleNamespace(state=state, enabled=True)
    self.action_item.set_state = lambda s: setattr(self.action_item, "state", s)
    self.action_item.set_enabled = lambda e: setattr(self.action_item, "enabled", e)


class TestNavigationSettings(OpenpilotTestCase):
  def test_maps_panel(self):
    params = FakeParams(OsmLocationName="TW")
    made = []

    def toggle_item(title, desc, state, callback=None, icon="", enabled=True):
      made.append(SimpleNamespace(title=title, desc=desc, state=state, callback=callback))
      return Toggle(state)

    with mock.patch.object(tici_osm, "OsmState", lambda: mock.MagicMock(params=params)), \
         mock.patch.object(tici_osm, "SpeedLimitLayout", mock.MagicMock()), mock.patch.object(tici_osm, "Keyboard", mock.MagicMock()), \
         mock.patch.object(tici_osm, "toggle_item", toggle_item), mock.patch.object(tici_osm, "tr", lambda t: t), \
         mock.patch.object(tici_osm, "text_item", mock.MagicMock()), mock.patch.object(tici_osm, "button_item", mock.MagicMock()), \
         mock.patch.object(tici_osm, "Scroller", lambda items, **kw: SimpleNamespace(items=items, show_event=lambda: None)), \
         mock.patch("openpilot.selfdrive.ui.layouts.settings.top_common.tr", lambda t: t), \
         mock.patch("openpilot.selfdrive.ui.layouts.settings.top_common.pairing_code", return_value="123456"), \
         mock.patch.object(tici_osm, "ui_state", SimpleNamespace(navigation_enabled=False)) as state:
      page = tici_osm.OsmLayout()
      scroller = cast(SimpleNamespace, page._scroller)  # the stand-in, with its items
      assert scroller.items[0] is page._navigation  # first on the panel
      item = made[0]
      assert item.title() == "Navigation (alpha)" and "8082/nav" in item.desc() and "123456" in item.desc()  # the pairing code
      item.callback(True)
      assert params.values["NavigationEnabled"] and params.values["dp_dev_opview"] and state.navigation_enabled
      params.values["NavigationEnabled"] = False  # turned off from the phone
      page.show_event()
      assert page._navigation.action_item.state is False

  def test_opview_locked_on(self):
    params = FakeParams(NavigationEnabled=True, dp_dev_opview=False)
    page = object.__new__(tici_top.TopLayout)
    toggles = {"dp_dev_opview": Toggle(False), "DisableLateralLagLearning": Toggle(False)}
    vars(page).update(_params=params, _toggles=toggles)
    with mock.patch.object(tici_top, "ui_state", SimpleNamespace(engaged=False, alka_active=False, navigation_enabled=True)):
      page._refresh_toggles()
    assert params.values["dp_dev_opview"] and toggles["dp_dev_opview"].action_item.state  # on again, shown on
    params.values.update(NavigationEnabled=False, dp_dev_opview=False)
    page._refresh_toggles()
    assert not params.values["dp_dev_opview"]  # free again without navigation

  def test_opview_toggle_enabled(self):
    made = {}

    def toggle_item(title, desc, state, callback=None, icon="", enabled=True):
      made[title()] = enabled
      return Toggle(state)

    state = SimpleNamespace(engaged=False, alka_active=False, navigation_enabled=True)
    with mock.patch.object(tici_top, "toggle_item", toggle_item), mock.patch.object(tici_top, "button_item", mock.MagicMock()), \
         mock.patch.object(tici_top, "Params", lambda: FakeParams()), mock.patch.object(tici_top, "tr", lambda t: t), \
         mock.patch.object(tici_top, "Scroller", mock.MagicMock()), mock.patch.object(tici_top, "ui_state", state):
      tici_top.TopLayout()
      enabled = made["Enable opview"]
      assert callable(enabled) and not enabled()  # locked while navigation is on
      state.navigation_enabled = False
      assert enabled()
      assert "Navigation (alpha)" not in made  # on the maps panel now

  def test_qr_code_to_the_home_page(self):
    # Device > Navigation & DashCam: the fleet manager's home page (navigation and the recordings), not the recordings only
    with mock.patch.object(footage_dialog.HARDWARE, "get_ip_address", return_value="192.168.1.5"):
      assert footage_dialog.fleetmanager_url() == "http://192.168.1.5:8082/"
      assert footage_dialog.footage_url() == "http://192.168.1.5:8082/footage"  # the comma four's dialog, as it was
    for ip in ("", "--", None):
      with mock.patch.object(footage_dialog.HARDWARE, "get_ip_address", return_value=ip):
        assert footage_dialog.fleetmanager_url() == ""

  def test_comma_four_keeps_it(self):
    # the comma four has no maps panel for it: navigation stays on its TOP page, before opview
    from openpilot.selfdrive.ui.mici.layouts.settings.top import mici_toggles
    params = [param for param, *_ in mici_toggles()]
    assert params.index("NavigationEnabled") == params.index("dp_dev_opview") - 1 and params.count("NavigationEnabled") == 1
