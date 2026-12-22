"""TOP: road names with hanzi OpFont doesn't have (碇 of 石碇, 垵) are drawn from Noto Sans TC (runtime_font.py)"""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast
from unittest import mock

from fontTools.ttLib import TTFont

from openpilot.system.ui.lib import runtime_font
from openpilot.system.ui.lib.application import FONT_DIR
from openpilot.system.ui.lib.runtime_font import FALLBACK_FILE, RuntimeFont, _cmap_codepoints, font_codepoints

OPFONT = "OpFont-SemiBold.otf"
HANZI = range(0x4E00, 0xA000)


class TestRuntimeFont(unittest.TestCase):
  def setUp(self):
    font_codepoints.cache_clear()

  def test_cmap_as_fonttools_reads_it(self):
    # OpFont's cmap is format 12, the Noto subset's format 4
    for name in (OPFONT, "OpFont-Bold.otf", FALLBACK_FILE):
      path = Path(str(FONT_DIR.joinpath(name)))
      expected = {c for c, glyph in (TTFont(path).getBestCmap() or {}).items() if glyph != ".notdef"}
      assert _cmap_codepoints(path.read_bytes()) == expected, name

  def test_noto_has_all_of_opfonts_hanzi_and_more(self):
    opfont, noto = font_codepoints(OPFONT), font_codepoints(FALLBACK_FILE)
    assert opfont is not None and noto is not None
    # whatever OpFont draws in a Traditional Chinese name, Noto does too (OpFont's 1060 others are simplified and
    # Japanese forms, Noto Sans TC's subset has none of those)
    big5 = {c for c in opfont if c in HANZI and len(chr(c).encode("big5", "ignore")) == 2}
    assert len(big5) > 4500 and big5 <= noto  # 4955
    assert 0x7887 not in opfont and 0x57B5 not in opfont  # 碇, 垵
    assert {0x7887, 0x57B5} <= noto
    assert sum(c in HANZI for c in noto) > 15000

  def test_font_for_the_text(self):
    font = RuntimeFont(OPFONT)
    assert font.font_file_for("中山路") == OPFONT
    assert font.font_file_for("Main St") == OPFONT
    assert font.font_file_for("石碇") == FALLBACK_FILE
    assert font.font_file_for("碇內街 2段") == FALLBACK_FILE
    assert font.font_file_for("\U00020000") == OPFONT  # in neither: the first, as before
    # in neither whole: the one with more of them (it was the first, every rare hanzi lost for one OpFont-only character)
    opfont, noto = font_codepoints(OPFONT), font_codepoints(FALLBACK_FILE)
    assert opfont is not None and noto is not None
    only_opfont = chr(min(c for c in opfont - noto if c in HANZI))
    assert font.font_file_for("碇垵" + only_opfont) == FALLBACK_FILE  # 2 of 3 in Noto, 1 in OpFont
    assert font.font_file_for("中" + only_opfont + "碇") == OPFONT  # 2 each: the first
    assert RuntimeFont(OPFONT, fallback_file=None).font_file_for("石碇") == OPFONT

  def test_loads_from_that_file(self):
    loaded = []

    def load(path, size, codepoints, count):
      loaded.append((Path(path).name, codepoints))
      return SimpleNamespace(texture=SimpleNamespace(id=7))

    font = RuntimeFont(OPFONT)
    fallback = cast(Any, object())  # the app's font, unused: both load
    with mock.patch.multiple(runtime_font.rl, load_font_ex=load, set_texture_filter=lambda *a: None, unload_font=lambda f: None):
      font.get("石碇", fallback=fallback)
      font.get("中山路", fallback=fallback)
    assert [name for name, _ in loaded] == [FALLBACK_FILE, OPFONT]
    assert 0x7887 in loaded[0][1] and ord("A") in loaded[0][1]

  def test_kept_between_texts(self):
    # TOP: the whole font was loaded again, on the UI thread, whenever the text changed: a road name flickering at a
    # junction every few frames. Each file's font kept with the characters of the texts before it
    loaded, unloaded = [], []

    def load(path, size, codepoints, count):
      loaded.append((Path(path).name, set(codepoints)))
      return SimpleNamespace(texture=SimpleNamespace(id=len(loaded)))

    font = RuntimeFont(OPFONT)
    fallback = cast(Any, object())
    with mock.patch.multiple(runtime_font.rl, load_font_ex=load, set_texture_filter=lambda *a: None, unload_font=unloaded.append):
      for _ in range(10):  # back and forth at a junction, and a rare hanzi's road (Noto) in between
        a, b, c = font.get("中山路", fallback), font.get("民族路", fallback), font.get("石碇", fallback)
      assert len(loaded) == 3 and [name for name, _ in loaded] == [OPFONT, OPFONT, FALLBACK_FILE]
      assert {ord(ch) for ch in "中山民族路"} <= loaded[1][1] and a is b and a is not c and len(unloaded) == 1
      font.get("中山", fallback)  # characters it has: none loaded
      assert len(loaded) == 3
      with mock.patch.object(runtime_font, "MAX_CODEPOINTS", len(loaded[1][1])):
        font.get("中正路", fallback)  # past MAX_CODEPOINTS: loaded with its own only
      assert len(loaded) == 4 and loaded[3][1] == set(runtime_font.ASCII) | {ord(ch) for ch in "中正路"}
      font._unload()
      assert len(unloaded) == 4  # both files' fonts unloaded with it

  def test_slow_load_logged(self):
    # how long a load takes on the device's UI thread, from its logs: one longer than a frame is logged
    clock = iter([0., 0.005, 10., 10.050, 11., 11.050, 21., 21.030])
    font = RuntimeFont(OPFONT)
    with mock.patch.multiple(runtime_font.rl, load_font_ex=lambda *a: SimpleNamespace(texture=SimpleNamespace(id=1)),
                             set_texture_filter=lambda *a: None, unload_font=lambda f: None), \
         mock.patch.object(runtime_font.time, "monotonic", lambda: next(clock)), mock.patch.object(runtime_font, "cloudlog") as log:
      font.get("中山路", cast(Any, None))  # 5 ms: not logged
      assert log.warning.call_count == 0
      font.get("民族路", cast(Any, None))  # 50 ms
      assert log.warning.call_count == 1 and "50 ms" in log.warning.call_args[0][0]
      font.get("中正路", cast(Any, None))  # 50 ms again, a second later: once SLOW_LOG_S at most
      assert log.warning.call_count == 1
      font.get("光復路", cast(Any, None))
      assert log.warning.call_count == 2 and "(2 past 16 ms)" in log.warning.call_args[0][0]

  def test_missing_or_lfs_pointer(self):
    with tempfile.TemporaryDirectory() as d:
      Path(d, "Pointer.otf").write_bytes(b"version https://git-lfs.github.com/spec/v1\noid sha256:00\nsize 1\n")
      with mock.patch.object(runtime_font, "FONT_DIR", Path(d)):
        assert font_codepoints("Pointer.otf") is None
        assert font_codepoints("Missing.otf") is None
        # neither fallback usable: the font file asked for
        assert RuntimeFont("Pointer.otf", fallback_file="Missing.otf").font_file_for("石碇") == "Pointer.otf"


if __name__ == "__main__":
  unittest.main()
