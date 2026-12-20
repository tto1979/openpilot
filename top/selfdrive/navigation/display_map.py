"""TOP: the navigation panel's map in the style of Google Maps (top_navigation.py on the comma 3 / 3X), rendered by
navmapd. Seen from behind and above the car, headed along the route: land, parks and water, the roads in their
colors, the route in blue, buildings in 3D, a haze far ahead, the car's arrow and the destination's pin. The road
names are given as labels for the UI to draw (it has the fonts; the device has no text rasterizer for numpy).

Upstream's 256x256 map (renderer.py) stays the navigation model's: its training style can't change. Pure numpy
(raster.py), no OpenCV or Pillow on the device.

Coordinates: tiles in normalized Web Mercator (x east, y south, 0..1), the car's surroundings in meters (right,
ahead, up), the frame in pixels (x right, y down)."""
import json
import math
import struct
from dataclasses import dataclass, field

import numpy as np

from openpilot.top.selfdrive.navigation import raster

WIDTH, HEIGHT = 572, 760  # the panel's map area: (620 - 2 * 24) x (1080 - 230 - 90)
EARTH_CIRCUMFERENCE = 40075016.68557849

# camera: the car this far down the frame, the view tilted this far from looking straight down
CAR_ROW = 0.76
TILT = math.radians(52)
FOCAL = 1000.0  # pixels: a vertical field of view of about 41 degrees
CUT_MARGIN = 40.0  # pixels below the frame where the ground is cut off
# how far ahead things are drawn, as the rows of the frame where the ground is that far (so they follow the zoom):
# the haze from FOG_ROW up, thick at FAR_ROW where nothing more is drawn; buildings up to BUILDING_ROW
FAR_ROW, FOG_ROW, BUILDING_ROW = 0.08, 0.32, 0.25
FAR = 1500.0  # meters at most
BUILDING_RANGE = 650.0  # meters at most: a city at highway zoom would be too many buildings
SMALL_BUILDING = 60.0  # m2: buildings smaller than this only half as far
MAX_HEIGHT = 90.0  # meters: taller ones would hide the road ahead
DEFAULT_HEIGHT = 8.0

# zoom: meters per pixel at the car for the speed (km/h), closer in town as Google's navigation does
ZOOM_SPEEDS = (0.0, 30.0, 60.0, 100.0)
ZOOM_SCALES = (0.45, 0.55, 0.8, 1.2)


def color(r: int, g: int, b: int) -> np.ndarray:
  return np.array((r, g, b), dtype=np.uint8)


def packed(rgb) -> int:
  return raster.pack(*(int(v) for v in rgb))


LAND = color(241, 242, 244)
HAZE = color(226, 231, 237)
ROOF = color(239, 240, 243)
WALL_LIT = color(226, 228, 233)
WALL_DARK = color(203, 207, 215)
ROUTE = color(66, 133, 244)
ROUTE_CASING = color(25, 96, 204)
CAR = color(26, 115, 232)
WHITE = color(255, 255, 255)
PIN = color(234, 67, 53)
PIN_DARK = color(165, 39, 32)
LIGHT = np.array((-0.6, 0.8))  # buildings lit from the north-west (east, north)

# areas, drawn in this order
PARK, SCHOOL, HOSPITAL, SAND, AIRPORT, WATER = range(6)
AREA_COLORS = np.array([(204, 236, 199), (247, 240, 222), (252, 232, 230), (246, 238, 214), (230, 232, 238),
                        (170, 216, 250)], dtype=np.uint8)

# lines: width in meters, casing (each side) in meters, minimum width in pixels, fill and casing colors,
# how far ahead they're drawn, and whether their names are labeled
MOTORWAY, MOTORWAY_LINK, PRIMARY, SECONDARY, LINK, STREET, SERVICE, RAIL, WATERWAY = range(9)


@dataclass(frozen=True)
class LineStyle:
  width: float
  casing: float
  min_pixels: float
  fill: tuple[int, int, int]
  edge: tuple[int, int, int] | None
  reach: float = FAR  # meters ahead at most
  labeled: bool = True


LINE_STYLES = (
  LineStyle(17, 1.6, 3.5, (252, 214, 112), (226, 170, 68)),
  LineStyle(9, 1.2, 2.0, (252, 214, 112), (226, 170, 68), labeled=False),
  LineStyle(15, 1.5, 3.0, (255, 255, 255), (200, 204, 212)),
  LineStyle(12, 1.3, 2.5, (255, 255, 255), (206, 210, 217)),
  LineStyle(8, 1.0, 1.5, (255, 255, 255), (206, 210, 217), labeled=False),
  LineStyle(8, 1.0, 1.5, (255, 255, 255), (214, 217, 222), reach=650),
  LineStyle(4.5, 0.8, 1.0, (255, 255, 255), (220, 222, 227), reach=280, labeled=False),
  LineStyle(2.5, 0.0, 1.0, (180, 186, 196), None, reach=650, labeled=False),
  LineStyle(7, 0.0, 1.5, (170, 216, 250), None, labeled=False),
)
# the order roads are drawn and labeled in: the most important last (on top), labeled first
DRAW_ORDER = (WATERWAY, RAIL, SERVICE, STREET, LINK, MOTORWAY_LINK, SECONDARY, PRIMARY, MOTORWAY)
ROUTE_WIDTH, ROUTE_CASING_WIDTH, ROUTE_MIN_PIXELS = 9.0, 1.5, 7.0
LABEL_LIMIT = 7
LABEL_CHAR = (26, 14)  # pixels per CJK / other character, for spacing labels apart
LABEL_HEIGHT = 34
LABEL_SPOTS = (0.5, 0.3, 0.7, 0.15, 0.85)  # where along a road's piece on screen its label may go, in this order
FRAME_BYTES = WIDTH * HEIGHT * 4  # RGBA
LABEL_BYTES = 4096  # after the pixels: the labels' length (uint32) and JSON


def pack_labels(labels: list[tuple[float, float, str]]) -> bytes:
  """the labels block after a frame's pixels: as many labels as fit"""
  labels = list(labels)
  while True:
    data = json.dumps([[x, y, text] for x, y, text in labels], ensure_ascii=False).encode('utf-8')
    if len(data) <= LABEL_BYTES - 4:
      return struct.pack('<I', len(data)) + data + bytes(LABEL_BYTES - 4 - len(data))
    labels.pop()


def unpack_labels(block) -> list[tuple[float, float, str]]:
  """the labels from the block after a frame's pixels; none if it's malformed"""
  try:
    length = struct.unpack_from('<I', block, 0)[0]
    if not 0 < length <= LABEL_BYTES - 4:
      return []
    labels = json.loads(bytes(block[4:4 + length]).decode('utf-8'))
    return [(float(x), float(y), str(text)) for x, y, text in labels][:LABEL_LIMIT]
  except (ValueError, TypeError, struct.error):
    return []


@dataclass
class TileFeatures:
  """One tile's map, in fractions of the tile (x right, y down)"""
  areas: list[tuple[int, list[np.ndarray]]] = field(default_factory=list)  # (kind, rings)
  lines: list[tuple[int, np.ndarray, int, str]] = field(default_factory=list)  # (style, points, level, name)
  buildings: list[tuple[list[np.ndarray], float, float]] = field(default_factory=list)  # (rings, height, base)


def _rings(rings: list[np.ndarray]) -> list[np.ndarray]:
  """rings without a repeated closing point, at least triangles"""
  rings = [r[:-1] if len(r) > 1 and np.array_equal(r[0], r[-1]) else r for r in rings]
  return [r for r in rings if len(r) >= 3]


def signed_area(ring: np.ndarray) -> float:
  x, y = ring[:, 0], ring[:, 1]
  return float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y)) / 2


def _stack(points: list[np.ndarray]) -> np.ndarray:
  return np.concatenate(points) if points else np.empty((0, 2))


class TilePart:
  """One tile's features as flat arrays in Web Mercator, made once when the tile is loaded (the Python loops over
  features are here, not in each frame)."""

  def __init__(self, z: int, x: int, y: int, features: TileFeatures):
    scale = 1.0 / (1 << z)
    offset = np.array([x, y], dtype=np.float64)

    def mercator(points: np.ndarray) -> np.ndarray:
      return (np.asarray(points, dtype=np.float64) + offset) * scale

    area_points: list[np.ndarray] = []
    area_starts: list[int] = []
    area_ring_of: list[int] = []
    area_kinds: list[int] = []
    count = 0
    for kind, rings in features.areas:
      rings = _rings(rings)
      if not rings:
        continue
      for ring in rings:
        area_starts.append(count)
        area_ring_of.append(len(area_kinds))
        area_points.append(mercator(ring))
        count += len(ring)
      area_kinds.append(kind)
    self.area_points, self.area_starts = _stack(area_points), np.array(area_starts, dtype=np.int64)
    self.area_ring_of, self.area_kinds = np.array(area_ring_of, dtype=np.int64), np.array(area_kinds, dtype=np.int64)

    line_points: list[np.ndarray] = []
    line_starts: list[int] = []
    styles: list[int] = []
    levels: list[int] = []
    line_names: list[int] = []
    self.names: list[str] = []
    name_index: dict[str, int] = {}
    count = 0
    for style, points, level, name in features.lines:
      if len(points) < 2:
        continue
      line_starts.append(count)
      line_points.append(mercator(points))
      count += len(points)
      styles.append(style)
      levels.append(level)
      if name and name not in name_index:
        name_index[name] = len(self.names)
        self.names.append(name)
      line_names.append(name_index[name] if name else -1)
    self.line_points, self.line_starts = _stack(line_points), np.array(line_starts, dtype=np.int64)
    self.line_styles, self.line_levels = np.array(styles, dtype=np.int64), np.array(levels, dtype=np.int64)
    self.line_names = np.array(line_names, dtype=np.int64)

    building_points: list[np.ndarray] = []
    building_starts: list[int] = []
    building_ring_of: list[int] = []
    heights: list[float] = []
    bases: list[float] = []
    count = 0
    for rings, height, base in features.buildings:
      rings = _rings(rings)
      if not rings:
        continue
      # outer rings (the largest, and those wound as it) turned to Mapbox's winding: positive area with y down,
      # holes the other way, so that the outside of each wall is known (display_map draws the walls facing the camera)
      areas = [signed_area(r) for r in rings]
      outer_sign = np.sign(areas[int(np.argmax(np.abs(areas)))])
      for ring, area in zip(rings, areas, strict=True):
        if (area > 0) != (np.sign(area) == outer_sign):
          ring = ring[::-1]
        building_starts.append(count)
        building_ring_of.append(len(heights))
        building_points.append(mercator(ring))
        count += len(ring)
      heights.append(min(height if height > 0 else DEFAULT_HEIGHT, MAX_HEIGHT))
      bases.append(min(max(base, 0.0), MAX_HEIGHT - 1))
    self.building_points, self.building_starts = _stack(building_points), np.array(building_starts, dtype=np.int64)
    self.building_ring_of = np.array(building_ring_of, dtype=np.int64)
    self.building_heights, self.building_bases = np.array(heights, dtype=np.float64), np.array(bases, dtype=np.float64)


class Scene:
  """The tiles in view as flat arrays: the renderer's input, merged from their parts when the tiles in view change."""

  def __init__(self, parts: list[TilePart]):
    def merge(points: str, starts: str, owners: str, owner_count: str):
      """points, ring/line starts and owners concatenated: starts shifted by the points before, owners by the owners"""
      point_offsets = np.cumsum([0] + [len(getattr(p, points)) for p in parts])
      owner_offsets = np.cumsum([0] + [len(getattr(p, owner_count)) for p in parts])
      merged_points = _stack([getattr(p, points) for p in parts])
      merged_starts = np.concatenate([np.empty(0, dtype=np.int64)] + [getattr(p, starts) + point_offsets[i] for i, p in enumerate(parts)])
      merged_owners = (np.concatenate([np.empty(0, dtype=np.int64)] + [getattr(p, owners) + owner_offsets[i] for i, p in enumerate(parts)])
                       if owners else None)
      return merged_points, merged_starts, merged_owners

    def column(name: str, dtype) -> np.ndarray:
      return np.concatenate([np.empty(0, dtype=dtype)] + [getattr(p, name) for p in parts])

    self.area_points, area_starts, area_ring_of = merge('area_points', 'area_starts', 'area_ring_of', 'area_kinds')
    self.area_kinds = column('area_kinds', np.int64)
    self.area_edges = raster.edges_of_rings(self.area_points, area_starts, area_ring_of)

    self.line_points, starts, _ = merge('line_points', 'line_starts', '', 'line_styles')
    self.line_styles = column('line_styles', np.int64)
    self.line_levels = column('line_levels', np.int64)
    # the names of all tiles, each once: a road across two tiles is one road to label
    self.names: list[str] = []
    index: dict[str, int] = {}
    line_names = []
    for p in parts:
      mapping = np.array([index.setdefault(name, len(index)) for name in p.names] + [-1], dtype=np.int64)
      line_names.append(mapping[p.line_names])  # -1 (no name) picks the last: -1
    self.names = list(index)
    self.line_names = np.concatenate([np.empty(0, dtype=np.int64)] + line_names)
    ends = np.r_[starts[1:], len(self.line_points)] if len(starts) else starts
    segments = ends - starts - 1
    self.segment_line = np.repeat(np.arange(len(starts)), segments)
    self.segment_starts = np.repeat(starts - (np.cumsum(segments) - segments), segments) + np.arange(int(segments.sum()))

    self.building_points, ring_starts, ring_of = merge('building_points', 'building_starts', 'building_ring_of', 'building_heights')
    self.building_heights = column('building_heights', np.float64)
    self.building_bases = column('building_bases', np.float64)
    self.building_edges = raster.edges_of_rings(self.building_points, ring_starts, ring_of)
    count = len(self.building_heights)
    self.building_point_of = ring_of[np.repeat(np.arange(len(ring_of)), np.diff(np.r_[ring_starts, len(self.building_points)]))] \
      if len(ring_of) else np.empty(0, dtype=np.int64)
    points_per = np.maximum(np.bincount(self.building_point_of, minlength=count), 1)
    self.building_centers = np.column_stack([np.bincount(self.building_point_of, self.building_points[:, i], count) / points_per
                                             for i in range(2)]) if count else np.empty((0, 2))

  @classmethod
  def from_tiles(cls, tiles: dict[tuple[int, int, int], TileFeatures | None]) -> 'Scene':
    return cls([TilePart(z, x, y, f) for (z, x, y), f in tiles.items() if f is not None])

  @property
  def empty(self) -> bool:
    return not (len(self.area_kinds) or len(self.line_styles) or len(self.building_heights))


def zoom_for_speed(speed: float) -> float:
  """meters per pixel at the car for a speed in m/s"""
  return float(np.interp(speed * 3.6, ZOOM_SPEEDS, ZOOM_SCALES))


class Camera:
  """Behind and above the car, headed along a bearing (degrees clockwise from north), the car at CAR_ROW down the
  frame, meters_per_pixel there."""

  def __init__(self, longitude: float, latitude: float, bearing: float, meters_per_pixel: float,
               width: int = WIDTH, height: int = HEIGHT):
    self.width, self.height = width, height
    self.cx, self.cy = width / 2, height / 2
    self.car_row = CAR_ROW * height
    self.origin = np.array([(longitude + 180.0) / 360.0, (1.0 - math.asinh(math.tan(math.radians(latitude))) / math.pi) / 2.0])
    self.meters = EARTH_CIRCUMFERENCE * math.cos(math.radians(latitude))  # per normalized mercator unit, here
    b = math.radians(bearing)
    self.sin_b, self.cos_b = math.sin(b), math.cos(b)
    self.sin_t, self.cos_t = math.sin(TILT), math.cos(TILT)
    beta = math.atan((self.car_row - self.cy) / FOCAL)
    depression = math.pi / 2 - TILT + beta
    distance = meters_per_pixel * FOCAL / math.cos(beta)
    self.camera_height = distance * math.sin(depression)
    self.behind = distance * math.cos(depression)  # meters on the ground from below the camera to the car
    self.cut = self.ground_ahead(height + CUT_MARGIN)
    self.far = min(self.ground_ahead(FAR_ROW * height), FAR)
    self.fog_start = min(self.ground_ahead(FOG_ROW * height), self.far * 0.8)
    self.building_range = min(self.ground_ahead(BUILDING_ROW * height), BUILDING_RANGE)

  def local(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Mercator points to meters (right, ahead) of the car"""
    delta = points - self.origin
    delta[:, 0] = (delta[:, 0] + 0.5) % 1.0 - 0.5
    east, north = delta[:, 0] * self.meters, -delta[:, 1] * self.meters
    return east * self.cos_b - north * self.sin_b, east * self.sin_b + north * self.cos_b

  def project(self, right, ahead, up=0.0):
    """meters to pixels (x, y) and depth along the view"""
    forward = np.asarray(ahead) + self.behind
    down = np.asarray(up) - self.camera_height
    depth = forward * self.sin_t - down * self.cos_t
    with np.errstate(divide='ignore', invalid='ignore'):
      x = self.cx + FOCAL * np.asarray(right) / depth
      y = self.cy - FOCAL * (forward * self.cos_t + down * self.sin_t) / depth
    return x, y, depth

  def ground_ahead(self, row: float) -> float:
    """meters ahead of the car of the ground seen at a pixel row (inf above the horizon)"""
    k = (self.cy - row) / FOCAL
    below = self.cos_t - k * self.sin_t
    if below <= 0:
      return math.inf
    return self.camera_height * (self.sin_t + k * self.cos_t) / below - self.behind

  def ground_row(self, ahead) -> np.ndarray:
    return self.project(np.zeros_like(np.asarray(ahead, dtype=np.float64)), ahead)[1]

  def ground_point(self, x: float, ahead: float) -> tuple[float, float]:
    """meters (right, ahead) of the ground seen at a pixel column, that far ahead"""
    depth = (ahead + self.behind) * self.sin_t + self.camera_height * self.cos_t
    return (x - self.cx) * depth / FOCAL, ahead

  def mercator(self, right, ahead) -> np.ndarray:
    """meters (right, ahead) of the car to normalized Web Mercator"""
    right, ahead = np.asarray(right, dtype=np.float64), np.asarray(ahead, dtype=np.float64)
    east = right * self.cos_b + ahead * self.sin_b
    north = -right * self.sin_b + ahead * self.cos_b
    return np.column_stack([self.origin[0] + east / self.meters, self.origin[1] - north / self.meters])

  def tiles(self, zoom: int) -> list[tuple[int, int, int]]:
    """the tiles of a zoom the view can show, nearest first"""
    corners = [self.ground_point(x, ahead) for ahead in (self.cut, self.far) for x in (-60.0, self.width + 60.0)]
    corners.append((0.0, self.cut))
    points = self.mercator(*zip(*corners, strict=True)) * (1 << zoom)
    (x0, y0), (x1, y1) = np.floor(points.min(axis=0)).astype(int), np.floor(points.max(axis=0)).astype(int)
    count = 1 << zoom
    car = self.origin * count
    tiles = [(zoom, x % count, y) for x in range(x0, x1 + 1) for y in range(max(y0, 0), min(y1, count - 1) + 1)]
    return sorted(tiles, key=lambda t: (t[1] + 0.5 - car[0]) ** 2 + (t[2] + 0.5 - car[1]) ** 2)


def clip_ahead(r0, a0, r1, a1, low: float, high: float):
  """Edges in meters cut to low <= ahead <= high; the pieces cut off would be horizontal in the frame (ground at a
  constant distance), so filled polygons stay right. (r0, a0, r1, a1, kept)"""
  keep = ~(((a0 < low) & (a1 < low)) | ((a0 > high) & (a1 > high)))
  r0, a0, r1, a1 = r0[keep], a0[keep], r1[keep], a1[keep]
  with np.errstate(divide='ignore', invalid='ignore'):
    for bound, outside in ((low, np.less), (high, np.greater)):
      for (ra, aa, rb, ab) in ((0, 1, 2, 3), (2, 3, 0, 1)):
        values = [r0, a0, r1, a1]
        out = outside(values[aa], bound)
        t = (bound - values[aa]) / (values[ab] - values[aa])
        values[ra] = np.where(out, values[ra] + t * (values[rb] - values[ra]), values[ra])
        values[aa] = np.where(out, bound, values[aa])
        r0, a0, r1, a1 = values
  return r0, a0, r1, a1, keep


@dataclass
class Frame:
  image: np.ndarray  # (height, width) packed RGBA: raster.pack
  labels: list[tuple[float, float, str]]  # (x, y, road name): the center of each label, in pixels

  @property
  def rgba(self) -> np.ndarray:
    return self.image.view(np.uint8).reshape(*self.image.shape, 4)


def clip_to_box(x0, y0, x1, y1, box: tuple[float, float, float, float]):
  """Segments cut to a box (x0, y0, x1, y1), Liang-Barsky: (start, end fractions, visible)"""
  dx, dy = x1 - x0, y1 - y0
  low, high = np.zeros_like(x0), np.ones_like(x0)
  visible = np.isfinite(x0) & np.isfinite(y0) & np.isfinite(x1) & np.isfinite(y1)
  with np.errstate(divide='ignore', invalid='ignore'):
    for p, q in ((-dx, x0 - box[0]), (dx, box[2] - x0), (-dy, y0 - box[1]), (dy, box[3] - y0)):
      t = q / p
      low = np.where(p < 0, np.maximum(low, t), low)
      high = np.where(p > 0, np.minimum(high, t), high)
      visible &= ~((p == 0) & (q < 0))
  return low, high, visible & (low < high)


class DisplayMap:
  """Renders frames of a scene; the scene is swapped as the car moves on (set_scene)."""

  def __init__(self, width: int = WIDTH, height: int = HEIGHT):
    self.width, self.height = width, height
    self.scene: Scene | None = None

  def set_scene(self, scene: Scene | None):
    self.scene = scene

  def render(self, longitude: float, latitude: float, bearing: float, meters_per_pixel: float,
             route: np.ndarray | None = None, destination: tuple[float, float] | None = None) -> Frame:
    """route: the rest of the route from the car, (longitude, latitude) points; destination: (longitude, latitude)"""
    camera = Camera(longitude, latitude, bearing, meters_per_pixel, self.width, self.height)
    image = np.full((self.height, self.width), packed(LAND), dtype=np.uint32)
    labels: list[tuple[float, float, str]] = []
    scene = self.scene
    segments = None
    if scene is not None:
      self._areas(image, camera, scene)
      segments = self._roads(image, camera, scene)
      self._buildings(image, camera, scene)
    # the route over the buildings, as Google's: never hidden
    if route is not None and len(route) >= 2:
      self._route(image, camera, route)
    self._haze(image, camera)
    if destination is not None:
      self._pin(image, camera, destination)
    self._car(image, camera)
    if scene is not None and segments is not None:
      labels = self._labels(camera, scene, *segments)
    return Frame(image, labels)

  # ground
  def _areas(self, image: np.ndarray, camera: Camera, scene: Scene):
    if not len(scene.area_kinds):
      return
    starts, ends, polygon = scene.area_edges
    r, a = camera.local(scene.area_points)
    r0, a0, r1, a1, kept = clip_ahead(r[starts], a[starts], r[ends], a[ends], camera.cut, camera.far)
    x0, y0, _ = camera.project(r0, a0)
    x1, y1, _ = camera.project(r1, a1)
    polygon = polygon[kept]
    kinds = scene.area_kinds[polygon]
    for kind in np.unique(kinds).tolist():  # in their drawing order: water over parks...
      chosen = kinds == kind
      raster.fill(image, x0[chosen], y0[chosen], x1[chosen], y1[chosen], polygon[chosen], packed(AREA_COLORS[kind]))

  def _stroke(self, camera: Camera, r0, a0, r1, a1, width_m, min_pixels):
    """Segments as quads (square ends, so they overlap at the joins): their edges in pixels, 4 per segment"""
    dr, da = r1 - r0, a1 - a0
    length = np.maximum(np.hypot(dr, da), 1e-6)
    ur, ua = dr / length, da / length
    _, _, depth = camera.project((r0 + r1) / 2, (a0 + a1) / 2)
    half = np.maximum(width_m, min_pixels * np.maximum(depth, 1.0) / FOCAL) / 2  # never thinner than min_pixels
    er, ea = ur * half, ua * half
    nr, na = -ua * half, ur * half
    cr = np.stack([r0 - er + nr, r1 + er + nr, r1 + er - nr, r0 - er - nr], axis=1).reshape(-1)
    ca = np.stack([a0 - ea + na, a1 + ea + na, a1 + ea - na, a0 - ea - na], axis=1).reshape(-1)
    return self._closed_shapes(camera, cr, ca, 4)

  def _closed_shapes(self, camera: Camera, cr, ca, sides: int):
    """Ground polygons of `sides` corners each (corner arrays in meters) as edges in pixels"""
    count = len(cr) // sides
    nxt = np.arange(sides * count).reshape(count, sides)[:, list(range(1, sides)) + [0]].reshape(-1)
    r0, a0, r1, a1, kept = clip_ahead(cr, ca, cr[nxt], ca[nxt], camera.cut, camera.far)
    x0, y0, _ = camera.project(r0, a0)
    x1, y1, _ = camera.project(r1, a1)
    return x0, y0, x1, y1, np.repeat(np.arange(count), sides)[kept]

  def _roads(self, image: np.ndarray, camera: Camera, scene: Scene):
    if not len(scene.segment_starts):
      return None
    r, a = camera.local(scene.line_points)
    s, e = scene.segment_starts, scene.segment_starts + 1
    line = scene.segment_line
    style = scene.line_styles[line]
    reach = np.array([st.reach for st in LINE_STYLES])[style]
    side = np.maximum(a[s], a[e]) * 0.7 + 300  # meters to the side that can be in view
    visible = ((np.maximum(a[s], a[e]) >= camera.cut) & (np.minimum(a[s], a[e]) <= np.minimum(reach, camera.far)) &
               (np.minimum(np.abs(r[s]), np.abs(r[e])) <= side))
    s, e, line, style = s[visible], e[visible], line[visible], style[visible]
    level = scene.line_levels[line]
    # tunnels pale and under everything, then the casings and fills from the least important road up, then bridges
    for lvl in (-1, 0, 1):
      on_level = level == lvl
      if not on_level.any():
        continue
      present = sorted(set(style[on_level].tolist()), key=DRAW_ORDER.index)
      for casing in (True, False):
        for st in present:
          spec = LINE_STYLES[st]
          if casing and (spec.edge is None or lvl < 0):
            continue
          fill_color = (232, 234, 238) if lvl < 0 else spec.edge if casing else spec.fill
          chosen = on_level & (style == st)
          width = spec.width + (2 * spec.casing if casing else 0)
          pixels = spec.min_pixels + (2.0 if casing else 0.0)
          raster.fill(image, *self._stroke(camera, r[s[chosen]], a[s[chosen]], r[e[chosen]], a[e[chosen]], width, pixels),
                      packed(fill_color), convex=True)
    return r, a, s, e, line

  def _route(self, image: np.ndarray, camera: Camera, route: np.ndarray):
    lon_lat = np.asarray(route, dtype=np.float64)
    points = np.column_stack([(lon_lat[:, 0] + 180.0) / 360.0, (1.0 - np.arcsinh(np.tan(np.radians(lon_lat[:, 1]))) / np.pi) / 2.0])
    r, a = camera.local(points)
    r0, a0, r1, a1 = r[:-1], a[:-1], r[1:], a[1:]
    near = (np.maximum(a0, a1) >= camera.cut) & (np.minimum(a0, a1) <= camera.far)
    if not near.any():
      return
    joins = np.flatnonzero(near[:-1] & near[1:])  # bends between two drawn segments
    r0, a0, r1, a1 = r0[near], a0[near], r1[near], a1[near]
    jr, ja = r[1:-1][joins], a[1:-1][joins]
    angles = np.arange(8) * (np.pi / 4)
    for width, pixels, fill_color in ((ROUTE_WIDTH + 2 * ROUTE_CASING_WIDTH, ROUTE_MIN_PIXELS + 3, ROUTE_CASING),
                                      (ROUTE_WIDTH, ROUTE_MIN_PIXELS, ROUTE)):
      raster.fill(image, *self._stroke(camera, r0, a0, r1, a1, width, pixels), packed(fill_color), convex=True)
      if len(jr):  # round joins: octagons at the bends
        _, _, depth = camera.project(jr, ja)
        half = np.maximum(width, pixels * np.maximum(depth, 1.0) / FOCAL) / 2
        cr = (jr[:, None] + half[:, None] * np.cos(angles)).reshape(-1)
        ca = (ja[:, None] + half[:, None] * np.sin(angles)).reshape(-1)
        raster.fill(image, *self._closed_shapes(camera, cr, ca, 8), packed(fill_color), convex=True)

  # buildings
  def _buildings(self, image: np.ndarray, camera: Camera, scene: Scene):
    count = len(scene.building_heights)
    if not count:
      return
    cr, ca = camera.local(scene.building_centers.copy())
    r, a = camera.local(scene.building_points)
    point_of = scene.building_point_of
    # in view: all of it past the cut, near enough (small ones nearer), not far to the side
    low = np.full(count, np.inf)
    np.minimum.at(low, point_of, a)
    reach_r, reach_a = np.zeros(count), np.zeros(count)
    np.maximum.at(reach_r, point_of, np.abs(r - cr[point_of]))
    np.maximum.at(reach_a, point_of, np.abs(a - ca[point_of]))
    size = 4 * reach_r * reach_a  # bounding box, m2
    near = ca <= np.where(size < SMALL_BUILDING, camera.building_range / 2, camera.building_range)
    shown = (low > camera.cut + 5) & near & (np.abs(cr) <= ca * 0.75 + 250)
    if not shown.any():
      return
    starts, ends, edge_building = scene.building_edges
    keep = shown[edge_building]
    starts, ends, edge_building = starts[keep], ends[keep], edge_building[keep]
    heights, bases = scene.building_heights, scene.building_bases
    # painter's order: the farthest building first (by the depth of its center at half its height)
    _, _, center_depth = camera.project(cr, ca, heights / 2)
    rank = np.empty(count, dtype=np.int64)
    rank[np.argsort(-np.where(shown, center_depth, -np.inf), kind='stable')] = np.arange(count)

    # walls: a quad per edge facing the camera (its outside toward it)
    pr, pa, qr, qa = r[starts], a[starts], r[ends], a[ends]
    # outward normals in meters (right, ahead): outer rings wound as Mapbox's (Scene), seen from above clockwise
    nr, na = -(qa - pa), qr - pr
    facing = ((0.0 - pr) * nr + (-camera.behind - pa) * na) > 0
    wall = np.flatnonzero(facing & ((qr != pr) | (qa != pa)))
    wall_building = edge_building[wall]
    top, base = heights[wall_building], bases[wall_building]
    wx, wy, wdepth = camera.project(np.stack([pr[wall], qr[wall], qr[wall], pr[wall]], axis=1),
                                    np.stack([pa[wall], qa[wall], qa[wall], pa[wall]], axis=1),
                                    np.stack([base, base, top, top], axis=1))
    # shading: how much the wall faces the light (in east / north)
    east = nr[wall] * camera.cos_b + na[wall] * camera.sin_b
    north = -nr[wall] * camera.sin_b + na[wall] * camera.cos_b
    lit = np.clip((east * LIGHT[0] + north * LIGHT[1]) / np.maximum(np.hypot(east, north), 1e-9), 0, 1)[:, None]
    wall_colors = raster.pack_array(WALL_DARK + (WALL_LIT.astype(np.float64) - WALL_DARK) * lit)
    walls = len(wall)
    nxt = [1, 2, 3, 0]
    wall_edges = (wx.reshape(-1), wy.reshape(-1), wx[:, nxt].reshape(-1), wy[:, nxt].reshape(-1),
                  np.repeat(np.arange(walls), 4), True)

    # roofs: the rings at the building's height
    roof_x, roof_y, _ = camera.project(r, a, heights[point_of])
    roofed = np.flatnonzero(shown)
    roof_of = np.full(count, -1, dtype=np.int64)
    roof_of[roofed] = walls + np.arange(len(roofed))
    roof_edges = (roof_x[starts], roof_y[starts], roof_x[ends], roof_y[ends], roof_of[edge_building], False)

    # order: by building, then its walls from far to near, then its roof
    within = np.zeros(walls, dtype=np.int64)
    if walls:
      by = np.lexsort((-wdepth.mean(axis=1), wall_building))
      firsts = np.r_[0, np.flatnonzero(np.diff(wall_building[by])) + 1]
      within[by] = np.arange(walls) - np.repeat(firsts, np.diff(np.r_[firsts, walls])) + 1
    order = np.concatenate([rank[wall_building] * 100000 + np.minimum(within, 99998), rank[roofed] * 100000 + 99999])
    colors = np.concatenate([wall_colors, np.full(len(roofed), packed(ROOF), dtype=np.uint32)])
    raster.fill_ordered(image, [wall_edges, roof_edges], colors, order)

  def _haze(self, image: np.ndarray, camera: Camera):
    """far ahead the map fades into a pale haze, as Google's"""
    rows = np.arange(self.height) + 0.5
    k = (camera.cy - rows) / FOCAL
    below = camera.cos_t - k * camera.sin_t
    with np.errstate(divide='ignore', invalid='ignore'):
      ahead = np.where(below > 0, camera.camera_height * (camera.sin_t + k * camera.cos_t) / below - camera.behind, np.inf)
    fade = np.clip((ahead - camera.fog_start) / (camera.far - camera.fog_start), 0, 1) ** 1.5
    hazy = np.flatnonzero(fade > 0)
    if len(hazy):
      band = slice(0, int(hazy[-1]) + 1)
      pixels = image.view(np.uint8).reshape(self.height, self.width, 4)[band, :, :3]
      alpha = fade[band][:, None, None]
      pixels[:] = (pixels * (1 - alpha) + HAZE * alpha).astype(np.uint8)

  # markers
  def _shape(self, image: np.ndarray, points: np.ndarray, fill_color) -> None:
    nxt = np.r_[1:len(points), 0]
    raster.fill(image, points[:, 0], points[:, 1], points[nxt, 0], points[nxt, 1], np.zeros(len(points), dtype=np.int64),
                packed(fill_color))

  def _car(self, image: np.ndarray, camera: Camera):
    """Google's navigation arrow: a blue chevron with a white rim, lying on the road"""
    x, y = camera.cx, camera.car_row
    squash = 0.72
    arrow = np.array([(0, -26), (19, 20), (0, 9), (-19, 20)], dtype=np.float64)
    rim = np.array([(0, -33), (25, 26), (0, 15), (-25, 26)], dtype=np.float64)
    for shape, fill_color in ((rim + (0, 4), (150, 158, 172)), (rim, WHITE), (arrow, CAR)):
      self._shape(image, np.column_stack([x + shape[:, 0], y + shape[:, 1] * squash]), fill_color)

  def _pin(self, image: np.ndarray, camera: Camera, destination: tuple[float, float]):
    lon, lat = destination
    point = np.array([[(lon + 180.0) / 360.0, (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0]])
    r, a = camera.local(point)
    if not camera.cut < a[0] < camera.far:
      return
    px, py, _ = camera.project(r, a)
    x, y = float(px[0]), float(py[0])
    if not (-30 < x < self.width + 30 and -10 < y < self.height + 60):
      return
    angles = np.linspace(0, 2 * np.pi, 20, endpoint=False)
    for radius, fill_color in ((15.0, PIN_DARK), (13.0, PIN)):
      self._shape(image, np.column_stack([x + radius * np.cos(angles), y - 34 + radius * np.sin(angles)]), fill_color)
      self._shape(image, np.array([(x - radius * 0.62, y - 26), (x + radius * 0.62, y - 26), (x, y + radius - 13)]), fill_color)
    self._shape(image, np.column_stack([x + 5 * np.cos(angles), y - 34 + 5 * np.sin(angles)]), WHITE)

  # labels
  def _labels(self, camera: Camera, scene: Scene, r, a, s, e, line) -> list[tuple[float, float, str]]:
    """Road names at the middle of the longest piece of each road on screen, the most important roads first, apart"""
    names = scene.line_names[line]
    style = scene.line_styles[line]
    labeled = np.array([st.labeled for st in LINE_STYLES])[style] & (names >= 0) & (scene.line_levels[line] >= 0)
    if not labeled.any():
      return []
    s, e, names, style = s[labeled], e[labeled], names[labeled], style[labeled]
    # the part on the ground before the haze, then on screen away from the edges
    r0, a0, r1, a1, kept = clip_ahead(r[s], a[s], r[e], a[e], max(camera.cut, 0.0), camera.fog_start)
    names, style = names[kept], style[kept]
    x0, y0, _ = camera.project(r0, a0)
    x1, y1, _ = camera.project(r1, a1)
    box = (45.0, self.height * 0.15, self.width - 45.0, self.height - 30.0)
    low, high, visible = clip_to_box(x0, y0, x1, y1, box)
    length = (high - low) * np.hypot(x1 - x0, y1 - y0)
    candidates = np.flatnonzero(visible & (length > 40))
    if not len(candidates):
      return []
    best: dict[int, int] = {}  # per name its longest piece on screen
    for i in candidates[np.argsort(-length[candidates], kind='stable')].tolist():
      best.setdefault(int(names[i]), i)
    placed: list[tuple[float, float, float, float]] = []
    labels = []
    # the most important roads first, the nearest first among them
    for i in sorted(best.values(), key=lambda i: (-DRAW_ORDER.index(int(style[i])), float(a0[i] + a1[i]))):
      text = scene.names[int(names[i])]
      half = sum(LABEL_CHAR[0] if ord(c) > 0x2e7f else LABEL_CHAR[1] for c in text) / 2 + 12
      for along in LABEL_SPOTS:  # its middle, else elsewhere along it
        t = low[i] + along * (high[i] - low[i])
        x, y = float(x0[i] + t * (x1[i] - x0[i])), float(y0[i] + t * (y1[i] - y0[i]))
        rect = (x - half, y - LABEL_HEIGHT / 2, x + half, y + LABEL_HEIGHT / 2)
        if rect[0] < 0 or rect[2] > self.width or math.hypot(x - camera.cx, (y - camera.car_row) * 1.5) < 80:  # off the car's arrow
          continue
        if any(rect[0] < p[2] and p[0] < rect[2] and rect[1] < p[3] and p[1] < rect[3] for p in placed):
          continue
        placed.append(rect)
        labels.append((round(x, 1), round(y, 1), text))
        break
      if len(labels) >= LABEL_LIMIT:
        break
    return labels
