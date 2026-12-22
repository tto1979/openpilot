"""TOP: the learned curve (StarPilot's LearnedCurve, a 2.0 m/s^2 prior)"""
import itertools
import json
import math

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.selfdrive.controls.lib.curve_speed import learned
from openpilot.top.selfdrive.controls.lib.curve_speed.learned import BUCKET_COUNT, CALIBRATION_SAMPLES, CURVATURES, KEYS, MAX_COMFORT, \
  MIN_COMFORT, PRIOR, PRIOR_WEIGHT, LearnedCurve, bucket_index, monotone_fit


class TestLearnedCurve(OpenpilotTestCase):
  def test_prior_is_before(self):
    # nothing learned: V-TSC's and M-TSC's 2.0 for every curve, as before
    curve = LearnedCurve()
    for k in (0., 1e-5, 0.0005, 0.003, 0.01, 0.02, 0.05, -0.01):
      assert curve.comfort(k) == PRIOR == 2.0, k
    assert curve.progress == 0. and not curve.dirty

  def test_observations_move_their_bucket(self):
    curve = LearnedCurve()
    for _ in range(100):
      curve.observe(0.01, 2.6)
    # confidence 100 / (100 + PRIOR_WEIGHT): halfway from the prior, a little under it pooled with the unlearned sharper
    # buckets (at the prior, weighing FIT_PRIOR_WEIGHT each)
    i = bucket_index(0.01)
    sharper = BUCKET_COUNT - 1 - i
    pooled = ((2.0 + 2.6) / 2 * (100 + learned.FIT_PRIOR_WEIGHT) + 2.0 * sharper * learned.FIT_PRIOR_WEIGHT) / \
             (100 + learned.FIT_PRIOR_WEIGHT + sharper * learned.FIT_PRIOR_WEIGHT)
    assert abs(curve.comfort(CURVATURES[i]) - pooled) < 1e-9 and pooled > 2.28
    for k in CURVATURES[i + 1:] + CURVATURES[:i] + (0.05,):
      assert curve.comfort(k) == 2.0, k  # the others: as before (StarPilot's took every sharper one to the pooled value)
    assert curve.dirty and curve.revision == 100

  def test_gentle_curve_doesnt_raise_sharp_ones(self):
    # a radius-1000 m curve taken at 2.6: every sharper curve was taken 6 % faster after 5 s of it, 12 % after 30 s
    curve = LearnedCurve()
    i = bucket_index(0.001)
    for _ in range(2000):
      curve.observe(0.001, 2.6)
    # as fast as the gentler curve next to it at most (still at the prior): sqrt(a / k) doesn't rise with k
    assert abs(curve.comfort(CURVATURES[i]) - 2.0 * CURVATURES[i] / CURVATURES[i - 1]) < 1e-9
    for j in range(i + 1, BUCKET_COUNT):
      assert curve.comfort(CURVATURES[j]) == 2.0, j

  def test_fit_only_slows(self):
    # a gentle curve taken faster than a sharp one: the gentle one isn't taken faster than that sharp one (pooled down),
    # the sharp one isn't raised, and no bucket is over what it learned or, unlearned, over the prior
    curve = LearnedCurve()
    gentle, sharp = bucket_index(0.002), bucket_index(0.01)
    for _ in range(500):
      curve.observe(0.002, 2.6)
      curve.observe(0.01, 1.6)
    blended = {gentle: 2.0 + (2.6 - 2.0) * 500 / (500 + PRIOR_WEIGHT), sharp: 2.0 + (1.6 - 2.0) * 500 / (500 + PRIOR_WEIGHT)}
    assert abs(curve.comfort(CURVATURES[sharp]) - blended[sharp]) < 1e-9
    assert curve.comfort(CURVATURES[gentle]) < blended[gentle] - 0.3
    for j, k in enumerate(CURVATURES):
      assert curve.comfort(k) <= blended.get(j, PRIOR) + 1e-12, j
    assert monotone_fit([3., 1., 2.], [1, 1, 2]) == (2., 2., 2.)

  def test_sharper_not_faster(self):
    # learned slow on a gentle curve, fast on the next sharper one: its speed sqrt(a / k) isn't over the gentler one's
    curve = LearnedCurve()
    for _ in range(2000):
      curve.observe(CURVATURES[10], 1.2)
      curve.observe(CURVATURES[11], 2.6)
    ks = [CURVATURES[0] * (CURVATURES[-1] / CURVATURES[0]) ** (n / 2000) for n in range(2001)]
    speeds = [math.sqrt(curve.comfort(k) / k) for k in ks]
    assert all(b <= a + 1e-9 for a, b in itertools.pairwise(speeds))
    assert curve.comfort(CURVATURES[11]) < 2.0  # as fast as the gentler curve's at most

  def test_bounds(self):
    assert MAX_COMFORT == 2.6  # a curve 14 % faster than before at most (StarPilot's 3.2: 26 %)
    curve = LearnedCurve()
    for _ in range(5000):
      curve.observe(0.01, 9.)
      curve.observe(0.001, 0.2)
    assert curve.comfort(0.01) <= MAX_COMFORT and curve.comfort(0.001) >= MIN_COMFORT
    # a sample past MAX_COMFORT (a curvature measured wrong: 1000 m/s^2) is MAX_COMFORT: what's saved reads back
    curve.observe(0.01, 1000.)
    assert all(b["average"] <= MAX_COMFORT for b in curve.document()["buckets"].values())
    assert LearnedCurve.load(json.loads(json.dumps(curve.document())))[1]
    for bad in (math.nan, math.inf, -1.):
      with self.assertRaises(ValueError):
        curve.observe(0.01, bad)
    with self.assertRaises(ValueError):
      curve.comfort(math.nan)

  def test_keeps_following(self):
    # the history weighs HISTORY_WEIGHT at most: years of one habit don't hold a new one back forever
    curve = LearnedCurve()
    for _ in range(20000):
      curve.observe(0.01, 1.6)
    for _ in range(3000):
      curve.observe(0.01, 2.6)
    assert curve._buckets[bucket_index(0.01)].average > 2.55

  def test_nudge(self):
    curve = LearnedCurve()
    curve.nudge(0.01, 2.5)
    i = bucket_index(0.01)
    w = learned.NUDGE_WEIGHT
    assert abs(curve.comfort(0.0005) - 2.0) < 1e-9
    value = 2.0 + (2.5 - 2.0) * w / (w + PRIOR_WEIGHT)
    assert 2.01 < curve.comfort(CURVATURES[i]) < value < 2.03  # pooled with the sharper unlearned buckets; 5 s of curves
    curve.nudge(0.01, 99.)  # bounded
    assert curve.comfort(0.01) <= MAX_COMFORT

  def test_progress(self):
    curve = LearnedCurve()
    for _ in range(CALIBRATION_SAMPLES * 2):
      curve.observe(0.01, 2.)
    assert abs(curve.progress - 100. / BUCKET_COUNT) < 1e-9

  def test_document_round_trip(self):
    curve = LearnedCurve()
    for k, a in ((0.001, 1.7), (0.01, 2.4), (0.02, 2.8)):
      for _ in range(50):
        curve.observe(k, a)
    doc = json.loads(json.dumps(curve.document()))
    back, valid = LearnedCurve.load(doc)
    assert valid and not back.dirty
    for k in CURVATURES:
      assert abs(back.comfort(k) - curve.comfort(k)) < 1e-12
    assert LearnedCurve.load(None)[1] is True  # nothing saved yet

  def test_not_a_document(self):
    good = {"version": 1, "buckets": {KEYS[5]: {"average": 2.1, "count": 10}}}
    assert LearnedCurve.load(good)[1]
    bad = [
      [], "x", {}, {"version": 2, "buckets": {}}, {"version": True, "buckets": {}}, {"version": 1},
      {"version": 1, "buckets": [], "x": 1}, {"version": 1, "buckets": {"0.123": {"average": 2., "count": 1}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2., "count": 0}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2., "count": True}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2., "count": 1.5}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": math.nan, "count": 1}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": -1., "count": 1}}},
      {"version": 1, "buckets": {KEYS[0]: {"average": 2., "count": 1, "x": 0}}},
    ]
    for doc in bad:
      curve, valid = LearnedCurve.load(doc)
      assert not valid and curve.comfort(0.01) == PRIOR, doc
