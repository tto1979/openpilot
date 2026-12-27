#!/usr/bin/env python3
"""How far liveLocationKalman's velocityDevice is off the car's speed, by its std: what VALID_VEL_STD (locationd.cc) is from.

  python3 top/selfdrive/locationd/tests/velocity_std.py RLOG_OR_ROUTE...

Each liveLocationKalman against the carState before it: |norm(velocityDevice.value) - vEgo|, in bins of norm(velocityDevice.std).
0000005b--5b0ee494d6 (a comma 3X in Taipei, 19 segments, 22731 messages): 0-0.5 19632, 0.09 median, 0.98 max; 0.5-1 708, 0.28, 0.83;
1-2 51, 0.22, 0.63; 2-5 none; over 5 2340, 15.07, 19.00: before the first fix
"""
import sys
from itertools import pairwise

import numpy as np

from openpilot.tools.lib.logreader import LogReader

BINS = (0., 0.5, 1., 2., 5., np.inf)  # m/s


def offs(msgs) -> tuple[np.ndarray, np.ndarray]:
  """(norm of the std, how far off) of every message"""
  v_ego, rows = None, []
  for msg in msgs:
    which = msg.which()
    if which == 'carState':
      v_ego = msg.carState.vEgo
    elif which == 'liveLocationKalman' and v_ego is not None:
      velocity = msg.liveLocationKalman.velocityDevice
      rows.append((np.linalg.norm(velocity.std), abs(np.linalg.norm(velocity.value) - v_ego)))
  std, off = np.array(rows, dtype=float).reshape(-1, 2).T
  return std, off


def main(paths: list[str]) -> None:
  std, off = (np.concatenate(x) for x in zip(*(offs(LogReader(path)) for path in paths), strict=True))
  print(f"{len(std)} messages\nstd (m/s)   messages  off carState's speed (m/s): median    95 %     max")
  for low, high in pairwise(BINS):
    here = off[(std >= low) & (std < high)]
    numbers = " ".join(f"{x:7.2f}" for x in (*np.percentile(here, (50, 95)), here.max())) if len(here) else ""
    print(f"{low:3g} - {high:<4g} {len(here):9d}                                    {numbers}")


if __name__ == "__main__":
  main(sys.argv[1:])
