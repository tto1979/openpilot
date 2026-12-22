"""
TOP: the lateral acceleration the driver takes curves at, learned by curvature. From StarPilot's LearnedCurve
(openpilot/starpilot/curve_speed/learning.py, firestar5683 and StarPilot contributors, MIT: LICENSE here): 24 logarithmic
curvature buckets (radius 50-2000 m), each a weighted average of what was seen, blended with a prior by its count,
between MIN_COMFORT and MAX_COMFORT.

TOP's prior is 2.0 m/s^2 for every curvature, what V-TSC and M-TSC took curves at before: nothing changes until it has
learned (StarPilot's rose from 1.5 to 2.9). TOP: what was learned only slows a curve it wasn't learned for, never takes it
faster. StarPilot fitted the buckets to rise with curvature (a sharper curve not taken at less), so a gentle curve taken
fast raised every sharper one, never driven that fast: the fit here only lowers a bucket (a gentler curve isn't taken at
more than a sharper one the driver takes slower), and a sharper curve isn't taken faster than a gentler one. A saved
document that isn't one is refused whole, not partly read and later saved over.
"""
from bisect import bisect_left
from dataclasses import dataclass
import math
from typing import cast

BUCKET_COUNT = 24
MIN_CURVATURE = 0.0005  # 1/m: radius 2000 m
MAX_CURVATURE = 0.02  # radius 50 m; sharper ones count as this
GRID = tuple(MIN_CURVATURE * (MAX_CURVATURE / MIN_CURVATURE) ** (i / (BUCKET_COUNT - 1)) for i in range(BUCKET_COUNT))
KEYS = tuple(str(round(k, 6)) for k in GRID)
CURVATURES = tuple(float(key) for key in KEYS)
LOG_GRID = tuple(math.log(k) for k in GRID)

PRIOR = 2.0  # m/s^2, TOP: V-TSC's _A_LAT_REG_MAX and M-TSC's (mapd at MAPD_CURVE_LAT_A)
MIN_COMFORT = 1.2
# TOP: 2.6, a curve up to 14 % faster than before (StarPilot: 3.2, 26 %): learned on a dry day, taken on a wet one too
MAX_COMFORT = 2.6
# samples are the learner's, one a second in a curve (learner.SAMPLE_INTERVAL_S): StarPilot's came 20 a second, the prior
# weighed 5 s of curves and 5 s at 2.6 took every sharper curve 6 % faster
HISTORY_WEIGHT = 600  # samples the history weighs at most against a new one: it keeps following the driver
PRIOR_WEIGHT = 100  # samples the prior weighs against a bucket's: 100 s of curves of that curvature for half of it
# TOP: what an unlearned bucket weighs in the fit (StarPilot: PRIOR_WEIGHT): learned buckets set it
FIT_PRIOR_WEIGHT = 1
CALIBRATION_SAMPLES = 200  # a bucket's samples for its share of progress
NUDGE_WEIGHT = 5  # samples a feedback (gas or brake while slowing down for a curve) weighs (StarPilot: 20, a second)
MAX_COUNT = 2**53 - 1
DOCUMENT_VERSION = 1


def finite_number(value: object) -> bool:
  if type(value) not in (int, float):
    return False
  try:
    return math.isfinite(cast(float, value))
  except OverflowError:
    return False


def interpolate(x: float, xs: tuple[float, ...], ys: tuple[float, ...]) -> float:
  index = bisect_left(xs, x)
  if index == 0:
    return ys[0]
  if index == len(xs):
    return ys[-1]
  fraction = (x - xs[index - 1]) / (xs[index] - xs[index - 1])
  return ys[index - 1] * (1 - fraction) + ys[index] * fraction


def bucket_index(curvature: float) -> int:
  if not finite_number(curvature):
    raise ValueError("curvature must be finite")
  log_k = math.log(min(max(abs(curvature), MIN_CURVATURE), MAX_CURVATURE))
  return min(range(BUCKET_COUNT), key=lambda i: abs(LOG_GRID[i] - log_k))


def monotone_fit(values: list[float], weights: list[int]) -> tuple[float, ...]:
  """weighted pool-adjacent-violators: the closest fit that rises with curvature"""
  blocks: list[tuple[float, int, int]] = []
  for value, weight in zip(values, weights, strict=True):
    blocks.append((value, weight, 1))
    while len(blocks) >= 2 and blocks[-2][0] > blocks[-1][0]:
      right, left = blocks.pop(), blocks.pop()
      total = left[1] + right[1]
      blocks.append((left[0] * (left[1] / total) + right[0] * (right[1] / total), total, left[2] + right[2]))
  return tuple(mean for mean, _weight, size in blocks for _ in range(size))


@dataclass(frozen=True)
class Bucket:
  average: float
  count: int


class LearnedCurve:
  def __init__(self):
    self._buckets: dict[int, Bucket] = {}
    self.revision = 0
    self.saved_revision = 0
    self._fit = (PRIOR,) * BUCKET_COUNT

  @classmethod
  def load(cls, document: object) -> tuple['LearnedCurve', bool]:
    """(the curve, whether the document was one): none (nothing learned yet) is; anything else that isn't a version-1
    document of valid buckets isn't, and nothing of it is taken"""
    curve = cls()
    if document is None:
      return curve, True
    if not isinstance(document, dict) or set(document) != {"version", "buckets"} or document["version"] != DOCUMENT_VERSION \
       or isinstance(document["version"], bool) or not isinstance(document["buckets"], dict) \
       or len(document["buckets"]) > BUCKET_COUNT:
      return curve, False
    buckets: dict[int, Bucket] = {}
    for key, value in document["buckets"].items():
      if key not in KEYS or not isinstance(value, dict) or set(value) != {"average", "count"}:
        return curve, False
      average, count = value["average"], value["count"]
      if not finite_number(average) or not 0. <= average <= 10. or type(count) is not int or not 0 < count <= MAX_COUNT:
        return curve, False
      buckets[KEYS.index(key)] = Bucket(float(average), count)
    curve._buckets = buckets
    curve._rebuild()
    return curve, True

  def document(self) -> dict:
    return {"version": DOCUMENT_VERSION,
            "buckets": {KEYS[i]: {"average": b.average, "count": b.count} for i, b in sorted(self._buckets.items())}}

  @property
  def dirty(self) -> bool:
    return self.revision != self.saved_revision

  @property
  def progress(self) -> float:
    """% learned: each bucket's share up to CALIBRATION_SAMPLES"""
    return 100. * sum(min(b.count / CALIBRATION_SAMPLES, 1.) for b in self._buckets.values()) / BUCKET_COUNT

  def comfort(self, curvature: float) -> float:
    """m/s^2 to take a curve of this curvature at"""
    if not finite_number(curvature):
      raise ValueError("curvature must be finite")
    return interpolate(abs(curvature), CURVATURES, self._fit)

  def observe(self, curvature: float, lateral_acceleration: float) -> None:
    """the driver took a curve of this curvature at this lateral acceleration (taken as MAX_COMFORT at most: a bucket's
    average stays one a saved document can have)"""
    if not finite_number(lateral_acceleration):
      raise ValueError("sample must be finite")
    self._record(curvature, min(lateral_acceleration, MAX_COMFORT), 1)

  def nudge(self, curvature: float, lateral_acceleration: float) -> None:
    """feedback: the driver wanted this one, weighs NUDGE_WEIGHT samples"""
    if not finite_number(lateral_acceleration):
      raise ValueError("sample must be finite")
    self._record(curvature, min(max(lateral_acceleration, MIN_COMFORT), MAX_COMFORT), NUDGE_WEIGHT)

  def _record(self, curvature: float, sample: float, weight: int) -> None:
    index = bucket_index(curvature)
    if not finite_number(sample) or sample < 0:
      raise ValueError("sample must be finite and not negative")
    old = self._buckets.get(index, Bucket(sample, 0))
    history = min(old.count, HISTORY_WEIGHT)
    total = history + weight
    self._buckets[index] = Bucket(old.average * (history / total) + sample * (weight / total), min(old.count + weight, MAX_COUNT))
    self.revision += 1
    self._rebuild()

  def _rebuild(self) -> None:
    values, weights = [], []
    for i in range(BUCKET_COUNT):
      sample = self._buckets.get(i, Bucket(PRIOR, 0))
      confidence = sample.count / (sample.count + PRIOR_WEIGHT)
      values.append(min(max(confidence * sample.average + (1 - confidence) * PRIOR, MIN_COMFORT), MAX_COMFORT))
      weights.append(sample.count + FIT_PRIOR_WEIGHT)
    # TOP: the fit to rise with curvature only lowers a bucket (one over a sharper one the driver takes slower), never
    # raises one over what it learned (a sharper curve under a gentler one taken fast: StarPilot's raised it, and every
    # unlearned sharper one with it)
    fit = [min(fitted, value) for fitted, value in zip(monotone_fit(values, weights), values, strict=True)]
    # nor is a sharper curve taken faster than a gentler one: sqrt(a / k) doesn't rise with k
    for i in range(1, BUCKET_COUNT):
      fit[i] = min(fit[i], fit[i - 1] * CURVATURES[i] / CURVATURES[i - 1])
    self._fit = tuple(fit)
