"""TOP: Chinese wraps between characters (wrap_text), not only at spaces: a sentence was one long "word" that started
a line of its own and then broke wherever it ran out of room"""
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.wrap_text import _join, _tokens


class TestWrapCjk(OpenpilotTestCase):
  def test_latin_words_unchanged(self):
    words = "plain english words here".split()
    assert _tokens(words) == [(w, True) for w in words]
    assert _join(_tokens(words)) == "plain english words here"

  def test_cjk_characters(self):
    text = "openpilot 透過觀察來學習開車。"
    tokens = _tokens(text.split())
    assert tokens[:3] == [("openpilot", True), ("透", True), ("過", False)]
    assert _join(tokens) == text

  def test_punctuation_stays_with_its_character(self):
    tokens = [t for t, _ in _tokens(["中文（繁體）。下一句，好"])]
    # no line starts with a closing mark or ends with an opening one
    assert tokens == ["中", "文", "（繁", "體）。", "下", "一", "句，", "好"]

  def test_punctuation_stays_with_a_latin_word(self):
    # it was alone at the start of the next line, and an opening one at the end of one
    tokens = [t for t, _ in _tokens("App（Android，opview）。用 NNFF（Neural Network）控制".split())]
    assert tokens == ["App", "（Android，", "opview）。", "用", "NNFF", "（Neural", "Network）", "控", "制"]
    assert _join(_tokens("（ 空".split())) == "（ 空"  # nothing after it

  def test_mixed_without_spaces(self):
    tokens = _tokens(["USB-C充電器"])
    assert tokens == [("USB-C", True), ("充", False), ("電", False), ("器", False)]
    assert _join(tokens) == "USB-C充電器"

  def test_description_cards_by_sentence(self):
    # C4's setting descriptions: a card per sentence, Chinese ones too, a closing quote kept with its sentence
    from openpilot.selfdrive.ui.mici.widgets.dialog import _paragraphs
    assert _paragraphs("One sentence. Another one! Last?") == ["One sentence.", "Another one!", "Last?"]
    assert _paragraphs("第一句。第二句「引號。」第三句！") == ["第一句。", "第二句「引號。」", "第三句！"]
    assert _paragraphs("authored\ncards") == ["authored", "cards"]

  def test_description_cards_by_clause(self):
    # a sentence too long for a card goes on with its next clause: it was cut wherever the card was full ("車道中" / "央。")
    from openpilot.selfdrive.ui.mici.widgets.dialog import _clause_end

    def on_card(text):
      words = _tokens(text.split())
      return _join(words[:_clause_end(words)])
    assert on_card("偏離標線車道中央（切彎）時，將車輛導回車道中") == "偏離標線車道中央（切彎）時，"
    assert on_card("慢速街道、變換車道中，以及車道線、方向") == "慢速街道、變換車道中，"  # a list stays together
    assert on_card("慢速街道、變換車道、轉動方向") == "慢速街道、變換車道、"
    assert on_card("好，這一張卡片幾乎都要留給下一張了") == "好，這一張卡片幾乎都要留給下一張了"  # too early
    assert on_card("plain english, as it was before") == "plain english, as it was before"
    # a description of several sentences on one line: after the last whole one
    assert on_card("第一句話，比較長。第二句，也") == "第一句話，比較長。"
    assert on_card("他說「好。」然後，走了") == "他說「好。」"
    assert on_card("One sentence here. Another (one") == "One sentence here."
    assert on_card("高速公路局（不用金鑰）和交通部（填入金") == "高速公路局（不用金鑰）"  # nothing better than a bracket
