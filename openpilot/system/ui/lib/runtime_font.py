"""
TOP: draw text with characters the prebuilt font atlases don't have (road names from mapd).

The UI fonts are loaded with the characters of the translations (and TOP's own text) only. RuntimeFont loads
the glyphs a given text needs from a TTF/OTF on the fly, on the UI thread. TOP: it keeps them, each file's with the
characters of the texts before it (up to MAX_CODEPOINTS): a name it had, or one of characters it had, is drawn with no
load. It loaded the whole font again whenever the text changed: a road name flickering at a junction loaded it every
few frames.

OpFont has 6316 hanzi: rarer ones in Taiwan's road and place names (碇 of 石碇, 垵) aren't in it. A text with any
of those is drawn whole from NotoSansTC-Bold.otf (Noto Sans TC, 15383 hanzi; OpFont's hanzi come from Noto too).
"""
import struct
import time
from functools import cache
from importlib.resources import as_file

import raylib_nb as rl
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import FONT_DIR

ASCII = range(32, 127)
FALLBACK_FILE = "NotoSansTC-Bold.otf"
MAX_CODEPOINTS = 1024  # a file's characters kept loaded: past them, it's loaded with the text's own again
SLOW_LOAD_S = 0.016  # a load on the UI thread longer than a frame (60 fps) is logged: how long, on the device
SLOW_LOG_S = 10.  # once this often at most (a road name a few frames each, every one new)


def _cmap_codepoints(data: bytes) -> frozenset[int]:
  """The characters an OpenType/TrueType font maps, from its cmap table (formats 4 and 12; no fontTools on the device)"""
  num_tables = struct.unpack_from(">H", data, 4)[0]
  cmap = next((offset for tag, _, offset, _ in (struct.unpack_from(">4sIII", data, 12 + 16 * i) for i in range(num_tables))
               if tag == b"cmap"), None)
  if cmap is None:
    return frozenset()
  subtables = {}
  for i in range(struct.unpack_from(">H", data, cmap + 2)[0]):
    platform, encoding, offset = struct.unpack_from(">HHI", data, cmap + 4 + 8 * i)
    subtables[(platform, encoding)] = cmap + offset
  codepoints: set[int] = set()
  # the full Unicode one, else the BMP one
  for key in ((3, 10), (0, 4), (0, 6), (3, 1), (0, 3), (0, 1), (0, 0)):
    if key not in subtables:
      continue
    at = subtables[key]
    fmt = struct.unpack_from(">H", data, at)[0]
    if fmt == 12:
      for g in range(struct.unpack_from(">I", data, at + 12)[0]):
        start, end, glyph = struct.unpack_from(">III", data, at + 16 + 12 * g)
        codepoints.update(c for i, c in enumerate(range(start, end + 1)) if glyph + i)
      return frozenset(codepoints)
    if fmt == 4:
      segments = struct.unpack_from(">H", data, at + 6)[0] // 2
      ends = at + 14
      starts = ends + 2 * segments + 2
      deltas = starts + 2 * segments
      range_offsets = deltas + 2 * segments
      for s in range(segments):
        end = struct.unpack_from(">H", data, ends + 2 * s)[0]
        start = struct.unpack_from(">H", data, starts + 2 * s)[0]
        delta = struct.unpack_from(">h", data, deltas + 2 * s)[0]
        range_offset = struct.unpack_from(">H", data, range_offsets + 2 * s)[0]
        for c in range(start, min(end, 0xFFFE) + 1):
          if range_offset == 0:
            glyph = (c + delta) & 0xFFFF
          else:
            glyph = struct.unpack_from(">H", data, range_offsets + 2 * s + range_offset + 2 * (c - start))[0]
            glyph = (glyph + delta) & 0xFFFF if glyph else 0
          if glyph:
            codepoints.add(c)
      return frozenset(codepoints)
  return frozenset()


@cache
def font_codepoints(font_file: str) -> frozenset[int] | None:
  """The characters of a font in the fonts folder, None where it's missing or a Git LFS pointer (not pulled)"""
  with as_file(FONT_DIR.joinpath(font_file)) as path:
    if not path.exists():
      return None
    data = path.read_bytes()
  if len(data) < 1024 and data.startswith(b"version https://git-lfs"):
    return None
  try:
    return _cmap_codepoints(data)
  except struct.error:
    return None


class RuntimeFont:
  def __init__(self, font_file: str = "OpFont-SemiBold.otf", size: int = 64, fallback_file: str | None = FALLBACK_FILE):
    self._font_file = font_file
    self._fallback_file = fallback_file
    self._size = size
    self._text: str | None = None
    self._file: str | None = None  # the text's file
    self._fonts: dict[str, tuple[rl.Font | None, frozenset[int]]] = {}  # file: (its font, the characters it has)
    self._slow_logged_at: float | None = None
    self._slow_since = 0  # slow loads not logged since

  def font_file_for(self, text: str) -> str:
    """The font file `text` is drawn from: the first one with all its characters (ASCII aside), else the one with the
    most of them (TOP: it was the first, whatever it lacked: a rare hanzi's road name with one OpFont-only character
    lost every rare one), the first of those"""
    needed = {ord(c) for c in text} - set(ASCII)
    files = [self._font_file] + ([self._fallback_file] if self._fallback_file else [])
    best, best_count = self._font_file, -1
    for name in files:
      have = font_codepoints(name)
      if have is None:
        continue
      if needed <= have:
        return name
      if len(needed & have) > best_count:
        best, best_count = name, len(needed & have)
    return best

  def get(self, text: str, fallback: rl.Font) -> rl.Font:
    """A font with all characters of `text` (plus ASCII), `fallback` if the font file can't be loaded."""
    if text != self._text:
      self._text = text
      self._file = self.font_file_for(text)
      needed = frozenset(ASCII) | {ord(c) for c in text}
      font, have = self._fonts.get(self._file, (None, frozenset()))
      if font is None or not needed <= have:
        wanted = needed | have if len(needed | have) <= MAX_CODEPOINTS else needed
        self._unload(self._file)
        self._fonts[self._file] = (self._load(self._file, sorted(wanted)), wanted)
    font = self._fonts.get(self._file, (None, frozenset()))[0] if self._file is not None else None
    return font if font is not None else fallback

  def _load(self, font_file: str, codepoints: list[int]) -> rl.Font | None:
    with as_file(FONT_DIR.joinpath(font_file)) as path:
      if path.exists():
        start = time.monotonic()
        font = rl.load_font_ex(path.as_posix(), self._size, codepoints, len(codepoints))
        now = time.monotonic()
        took = now - start
        if took > SLOW_LOAD_S:
          self._slow_since += 1
          if self._slow_logged_at is None or now - self._slow_logged_at >= SLOW_LOG_S:
            cloudlog.warning(f"runtime font: {font_file}, {len(codepoints)} characters loaded in {took * 1000:.0f} ms " +
                             f"({self._slow_since} past {SLOW_LOAD_S * 1000:.0f} ms)")
            self._slow_logged_at, self._slow_since = now, 0
        if font.texture.id != 0:
          rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
          return font
    return None

  def _unload(self, font_file: str | None = None):
    for name in [font_file] if font_file is not None else list(self._fonts):
      font = self._fonts.pop(name, (None, frozenset()))[0]
      if font is not None:
        rl.unload_font(font)

  def __del__(self):
    try:
      self._unload()
    except Exception:
      pass
