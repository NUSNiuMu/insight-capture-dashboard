"""MARVIN CCS joint-6/7 self-interference limit.

The vendor IK only checks each joint against its own range (``m_Output_IsJntExd``); python_doc_kine.md leaves
the joint-6/7 interference check to the caller. The *.MvKDCfg ``BD`` block (``load_config(...)["BD"][arm]``)
holds one curve per (j6, j7) sign quadrant, in the order ++, -+, --, +-, and ``a0*j6**2 + a1*j6 + a2`` is
the furthest j7 may go in that quadrant (the doc writes ``(a0^2)*j6``, which reads as a typo; a0 is 0 in
ccs_m6_40 anyway). For ccs_m6_40 this works out to ``|j7| <= 110.5 - 1.025 * |j6|``, which only bites past
``|j6| = 20`` deg. Other models ship all zeros, meaning no such limit.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np


def j67_within_limit(bd: Sequence[Sequence[float]] | None, joints_deg) -> np.ndarray:
    """Whether each configuration (``joints_deg``: 7 values or N x 7, degrees) is clear of the interference."""
    joints = np.asarray(joints_deg, dtype=np.float64)
    if bd is None or not np.any(np.asarray(bd, dtype=np.float64)):
        return np.ones(joints.shape[:-1], dtype=bool)
    coeffs = np.asarray(bd, dtype=np.float64)
    j6, j7 = joints[..., 5], joints[..., 6]
    # BD rows: 0 = (+, +), 1 = (-, +), 2 = (-, -), 3 = (+, -) for the signs of (j6, j7).
    rows = np.where(j6 >= 0, np.where(j7 >= 0, 0, 3), np.where(j7 >= 0, 1, 2))
    a0, a1, a2 = np.moveaxis(coeffs[rows], -1, 0)
    bound = a0 * j6**2 + a1 * j6 + a2
    return np.where(j7 >= 0, j7 <= bound, j7 >= bound)
