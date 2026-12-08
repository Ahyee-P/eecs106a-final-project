"""check_registration's correction fit: recovers a known board-frame error, and applying it
(T_reg * T_corr) puts the holes where they were touched."""

import numpy as np

from cc_tools.placement import fit_correction
from cc_tools import transforms as tf


def test_fit_recovers_known_error(board):
    T_err = tf.make_T(tf.rot_z(np.radians(0.6)), [0.004, -0.0055, 0.0037])
    z_lip = board.heights['lip_top']
    rows = []
    for h in (60, 64, 56, 0, 120, 10, 110):
        x, y = board.hole_xy(h)
        p = (T_err @ np.array([x, y, z_lip, 1.0]))[:3]
        rows.append({'hole': h, 'tip_board_m': list(p)})
    c = fit_correction(board, rows, 'lip')
    assert abs(c['dx_mm'] - 4.0) < 0.05 and abs(c['dy_mm'] + 5.5) < 0.05
    assert abs(c['dz_mm'] - 3.7) < 0.05 and abs(c['dyaw_deg'] - 0.6) < 0.01
    assert c['rms_after_mm'] < 0.01 and c['rms_before_mm'] > 4.0
    T_reg = tf.make_T(tf.rot_z(0.3), [0.5, 0.1, -0.02])
    T_true = T_reg @ np.array(c['T_correction'])
    for r in rows:                                      # corrected hole -> touched tip (base)
        x, y = board.hole_xy(r['hole'])
        hole_base = T_true @ np.array([x, y, z_lip, 1.0])
        tip_base = T_reg @ np.append(r['tip_board_m'], 1.0)
        assert np.allclose(hole_base, tip_base, atol=1e-6)


def test_needs_three_holes(board):
    rows = [{'hole': 60, 'tip_board_m': [0, 0, 0]}, {'hole': 64, 'tip_board_m': [0, 0, 0]}]
    assert fit_correction(board, rows) is None
