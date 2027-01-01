"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from bisect import bisect_right


def interp_scalar(x: float, xp, fp) -> float:
  """np.interp for one scalar on a short table, without numpy's per-call overhead."""
  if x <= xp[0]:
    return fp[0]
  if x >= xp[-1]:
    return fp[-1]
  i = bisect_right(xp, x) - 1
  return fp[i] + (fp[i + 1] - fp[i]) * (x - xp[i]) / (xp[i + 1] - xp[i])
