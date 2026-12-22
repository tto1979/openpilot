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
    # confidence 100 / (100 + PRIOR_WEIGHT): halfway from the prior; the unlearned sharper buckets (at the prior, weighing
    # FIT_PRIOR_WEIGHT each) pooled with it, as sharper curves aren't taken slower
    i = bucket_index(0.01)
    sharper = BUCKET_COUNT - 1 - i
    pooled = ((2.0 + 2.6) / 2 * (100 + learned.FIT_PRIOR_WEIGHT) + 2.0 * sharper * learned.FIT_PRIOR_WEIGHT) / \
             (100 + learned.FIT_PRIOR_WEIGHT + sharper * learned.FIT_PRIOR_WEIGHT)
    assert abs(curve.comfort(CURVATURES[i]) - pooled) < 1e-9 and pooled > 2.28
    assert curve.comfort(0.02) == curve.comfort(CURVATURES[i])  # sharper ones: not slower
    assert curve.comfort(0.0005) == 2.0  # gentler ones: unchanged
    assert curve.comfort(0.0005) <= curve.comfort(0.01) <= curve.comfort(0.02)  # rises with curvature
    assert curve.dirty and curve.revision == 100

  def test_rises_with_curvature(self):
    # a gentle curve taken faster than a sharp one isn't a sharp one taken slower: the fit pools them
    curve = LearnedCurve()
    for _ in range(500):
      curve.observe(0.002, 2.6)
      curve.observe(0.01, 1.6)
    values = [curve.comfort(k) for k in CURVATURES]
    assert all(b >= a - 1e-12 for a, b in itertools.pairwise(values))
    assert monotone_fit([3., 1., 2.], [1, 1, 2]) == (2., 2., 2.)

  def test_bounds(self):
    curve = LearnedCurve()
    for _ in range(5000):
      curve.observe(0.01, 9.)
      curve.observe(0.001, 0.2)
    assert curve.comfort(0.01) <= MAX_COMFORT and curve.comfort(0.001) >= MIN_COMFORT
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
    assert curve.comfort(CURVATURES[bucket_index(0.01)]) > 2.55

  def test_nudge(self):
    curve = LearnedCurve()
    curve.nudge(0.01, 2.5)
    i = bucket_index(0.01)
    w = learned.NUDGE_WEIGHT
    assert abs(curve.comfort(0.0005) - 2.0) < 1e-9
    value = 2.0 + (2.5 - 2.0) * w / (w + PRIOR_WEIGHT)
    assert 2.05 < curve.comfort(CURVATURES[i]) < value  # pooled with the sharper unlearned buckets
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
