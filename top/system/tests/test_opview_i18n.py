"""TOP: the opview API's and the fleet manager's language from the phone's Accept-Language (i18n.resolve_language)"""
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.system.opview_api import i18n


class TestResolveLanguage(OpenpilotTestCase):
  def resolve(self, accept, query=None, device="en"):
    with mock.patch.object(i18n, "Params") as params:
      params.return_value.get.return_value = device
      return i18n.resolve_language(query, accept)

  def test_chinese_scripts_and_regions(self):
    for accept, lang in (("zh-TW,zh;q=0.9", "zh-CHT"), ("zh-Hant-TW", "zh-CHT"), ("zh-HK", "zh-CHT"), ("zh", "zh-CHT"),
                         ("zh-CN,zh;q=0.9", "zh-CHS"), ("zh-Hans-CN", "zh-CHS"), ("zh-Hans", "zh-CHS"), ("zh-SG", "zh-CHS")):
      assert self.resolve(accept) == lang, accept

  def test_other_languages(self):
    assert self.resolve("pt-BR,pt;q=0.9") == "pt-BR"
    assert self.resolve("de-DE,de;q=0.9") == "de"
    assert self.resolve("ja-JP") == "ja"
    assert self.resolve("en-US,en;q=0.9") == "en"

  def test_query_then_device(self):
    assert self.resolve("en-US", query="zh-CHT") == "zh-CHT"
    assert self.resolve("xx-YY", device="zh-CHT") == "zh-CHT"
    assert self.resolve("", device="main_ko") == "ko"
    assert self.resolve(None, device="nope") == "en"
