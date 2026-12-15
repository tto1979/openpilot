"""TOP (B-16): downhill t_follow ramps in with the grade and moves at a limited rate; dynamic follow has no step"""
import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import DOWNHILL_FOLLOW_RATE, DOWNHILL_FOLLOW_TIME, LongitudinalMpc, \
                                                                       downhill_grade, get_dynamic_follow, get_T_FOLLOW

Personality = log.LongitudinalPersonality
PERSONALITIES = (Personality.relaxed, Personality.standard, Personality.aggressive)
DT = 0.05


def mpc() -> LongitudinalMpc:
  m = LongitudinalMpc.__new__(LongitudinalMpc)  # the follow time without the solver
  m.dt = DT
  m.downhill_follow = None
  return m


def old_add(grade: float) -> float:
  return 0.5 if grade > 0.04 else 0.0


class TestDownhillFollow(OpenpilotTestCase):
  def steady(self, grade: float) -> float:
    m = mpc()
    m.follow_time(20., Personality.standard, False, 0.)
    for _ in range(200):
      t = m.follow_time(20., Personality.standard, False, grade)
    return t - get_T_FOLLOW(Personality.standard)

  def test_ramped_centered_on_the_old_step(self):
    assert self.steady(0.0) == 0.0 and self.steady(-0.07) == 0.0  # flat, uphill
    assert self.steady(0.03) == 0.0 and abs(self.steady(0.04) - 0.25) < 1e-6 and self.steady(0.05) == DOWNHILL_FOLLOW_TIME
    grades = np.linspace(-0.1, 0.1, 2001)
    diffs = np.array([self.steady(g) - old_add(g) for g in grades])
    band = (grades > 0.03) & (grades < 0.05)
    assert (np.abs(diffs[~band]) < 1e-9).all()  # as before outside 0.03 .. 0.05
    assert np.abs(diffs).max() <= 0.25 + 1e-9 and abs(diffs[band].mean()) < 0.01  # as much more below 0.04 as less above

  def test_no_step(self):
    # it went +0.5 s in a frame at 0.04: 15 m of desired distance at 30 m/s
    m = mpc()
    m.follow_time(30., Personality.standard, False, 0.)
    adds = [m.follow_time(30., Personality.standard, False, 0.07) - get_T_FOLLOW(Personality.standard) for _ in range(60)]
    steps = np.diff([0.] + adds)
    assert steps.max() <= DOWNHILL_FOLLOW_RATE * DT + 1e-9
    assert adds[int(2.5 / DT) - 1] == DOWNHILL_FOLLOW_TIME  # in full within 2.5 s

  def test_pitch_hovering_at_the_old_threshold(self):
    # the old step went 0 / +0.5 s with each crossing: now the add moves at most 0.01 s (0.3 m at 30 m/s) a frame
    m = mpc()
    adds = [m.follow_time(30., Personality.standard, False, 0.039 if i % 2 else 0.041) for i in range(100)]
    assert np.abs(np.diff(adds)).max() * 30. <= 0.3 + 1e-9

  def test_first_frame_takes_the_grade(self):
    # started on a slope: in full at once, as before
    assert mpc().follow_time(20., Personality.standard, False, 0.07) == get_T_FOLLOW(Personality.standard) + DOWNHILL_FOLLOW_TIME

  def test_pitch_not_finite_is_flat(self):
    assert downhill_grade(float("nan")) == 0.0 and downhill_grade(float("inf")) == 0.0
    assert abs(downhill_grade(-0.07) - np.sin(0.07)) < 1e-12


class TestDynamicFollow(OpenpilotTestCase):
  OLD_X = [0., 6, 10., 10.01, 15., 27.7]
  OLD_Y = {Personality.relaxed: [1.7, 1.7, 1.9, 2.0, 2.1, 2.2],
           Personality.standard: [1.3, 1.4, 1.4, 1.45, 1.45, 1.5],
           Personality.aggressive: [1.0, 1.2, 1.1, 1.15, 1.15, 1.2]}

  def test_no_step_never_closer(self):
    # 10 -> 10.01 m/s was a step of up to 0.1 s
    v = np.arange(0., 35., 0.001)
    for p in PERSONALITIES:
      new = np.array([get_dynamic_follow(x, p) for x in v])
      old = np.interp(v, self.OLD_X, self.OLD_Y[p])
      assert np.abs(np.diff(new)).max() < 1e-3, p
      assert (new >= old - 1e-9).all(), p
      far = v >= 10.01
      assert np.abs(new[far] - old[far]).max() < 1e-3, p  # from 10 m/s on as before
