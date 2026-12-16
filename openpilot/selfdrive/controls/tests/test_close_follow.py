"""TOP: closer than the comfort distance the MPC moves its accel faster (CLOSE_RELIEF) and its danger zone starts at
0.9 of the distance (LEAD_DANGER_FACTOR). The solver is a stand-in: these check the weights and parameters it gets"""
from types import SimpleNamespace
from typing import cast
from unittest import mock

import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import A_CHANGE_COST, CLOSE_RELIEF_BP, CLOSE_RELIEF_V, J_EGO_COST, LEAD_DANGER_FACTOR, \
                                                                       LongitudinalMpc, get_close_relief, get_jerk_factor

Personality = log.LongitudinalPersonality


class FakeSolver:
  def __init__(self, *args):
    self.W: dict[int, np.ndarray] = {}
    self.p: dict[int, np.ndarray] = {}

  def reset(self):
    pass

  def set(self, i, key, value):
    if key == 'p':
      self.p[i] = np.array(value)

  def cost_set(self, i, key, value):
    if key == 'W':
      self.W[i] = np.array(value)

  def constraints_set(self, *args):
    pass

  def solve(self):
    return 0

  def get_stats(self, key):
    return [0.0]

  def get(self, i, key):
    return np.zeros(3 if key == 'x' else 1)


def radar(d_rel, v_lead):
  lead = SimpleNamespace(present=True, dRel=d_rel, vLead=v_lead, aLeadK=0.0, aLeadTau=1.5, modelProb=0.0)
  return SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(present=False))


class TestCloseFollow(OpenpilotTestCase):
  def setUp(self):
    with mock.patch.object(long_mpc, "AcadosOcpSolverCython", FakeSolver):
      self.mpc = LongitudinalMpc(SimpleNamespace(brand="honda", flags=0))
    self.base = get_jerk_factor(Personality.aggressive) * A_CHANGE_COST
    self.jerk = get_jerk_factor(Personality.aggressive) * J_EGO_COST

  @property
  def solver(self) -> FakeSolver:
    return cast(FakeSolver, self.mpc.solver)

  def update(self, d_rel, v_lead, v_ego=8.0):
    self.mpc.set_weights(True, personality=Personality.aggressive)
    self.mpc.set_cur_state(v_ego, 0.0)
    self.mpc.update(None, radar(d_rel, v_lead), personality=Personality.aggressive)
    return self.solver.W[0]

  def test_relief(self):
    assert get_close_relief(30., 25.) == 1.0 and get_close_relief(25., 25.) == 1.0  # at or beyond the distance: as upstream
    assert get_close_relief(0.7 * 25., 25.) == CLOSE_RELIEF_V[0] and get_close_relief(5., 25.) == CLOSE_RELIEF_V[0]
    assert abs(get_close_relief(0.85 * 25., 25.) - 0.55) < 1e-9
    assert get_close_relief(10., 0.) == 1.0  # no distance to keep (stopped, nothing ahead): not inside it

  def test_weights_inside_the_distance(self):
    # 3 m behind a lead 0.5 m/s slower at 8 m/s: 14 m of obstacle for ~25 m of comfort distance, deep inside the
    # relief whatever aggressive's T_FOLLOW is (6 m sat at 0.68-0.70 of it with 1.0-0.9 s, on the edge)
    x_obstacle = 3.0 + 7.5 ** 2 / (2 * long_mpc.COMFORT_BRAKE)
    desired = long_mpc.get_safe_obstacle_distance(8.0, long_mpc.get_T_FOLLOW(Personality.aggressive),
                                                  long_mpc.get_STOP_DISTANCE(Personality.aggressive))
    assert x_obstacle / desired < CLOSE_RELIEF_BP[0] - 0.05, "the lead has to be well inside the relief for this test"
    W = self.update(3.0, 7.5)
    assert abs(W[4, 4] - self.base * CLOSE_RELIEF_V[0]) < 1e-6  # the a-change weight, at the start of the plan
    assert W[5, 5] == self.jerk  # jerk as before
    assert all(abs(w[4, 4] - self.base * CLOSE_RELIEF_V[0] * np.interp(long_mpc.T_IDXS[i], [0.0, 1.0, 2.0], [1.0, 1.0, 0.0])) < 1e-6
               for i, w in self.solver.W.items() if i < long_mpc.N)

  def test_weights_at_the_distance(self):
    W = self.update(40.0, 8.0)
    assert W[4, 4] == self.base and W[5, 5] == self.jerk
    # inside, then back: the next update sets them back (set_weights every cycle, and update() itself)
    self.update(6.0, 7.5)
    self.mpc.set_cur_state(8.0, 0.0)
    self.mpc.update(None, radar(40.0, 8.0), personality=Personality.aggressive)
    assert self.solver.W[0][4, 4] == self.base

  def test_danger_factor(self):
    self.update(6.0, 7.5)
    assert LEAD_DANGER_FACTOR == 0.9 and all(p[5] == LEAD_DANGER_FACTOR for p in self.solver.p.values())
