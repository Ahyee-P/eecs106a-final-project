"""The dense ADMM solver: known solutions, equality rows, infeasible starts, and (when the
osqp package is installed) agreement with OSQP on random QPs."""

import numpy as np
import pytest

from cc_mpc.qp import INF, DenseADMM


def test_box_constrained_minimum():
    # min (x-3)^2 + (y+1)^2 s.t. 0 <= x <= 1, -5 <= y <= 5  ->  (1, -1)
    P = 2 * np.eye(2)
    q = np.array([-6.0, 2.0])
    A = np.eye(2)
    r = DenseADMM(eps_abs=1e-7, eps_rel=1e-7, max_iter=4000).solve(
        P, q, A, np.array([0.0, -5.0]), np.array([1.0, 5.0]))
    assert r.converged
    assert np.allclose(r.x, [1.0, -1.0], atol=1e-4)
    assert r.y[0] < 0 or r.y[0] > 0          # the active bound has a non-zero multiplier


def test_equality_and_one_sided_rows():
    # min x^2 + y^2 s.t. x + y = 1, x >= 0.8  ->  (0.8, 0.2)
    P = 2 * np.eye(2)
    q = np.zeros(2)
    A = np.array([[1.0, 1.0], [1.0, 0.0]])
    r = DenseADMM(eps_abs=1e-7, eps_rel=1e-7, max_iter=4000).solve(
        P, q, A, np.array([1.0, 0.8]), np.array([1.0, INF]))
    assert r.converged
    assert np.allclose(r.x, [0.8, 0.2], atol=1e-4)


def test_warm_start_needs_fewer_iterations():
    rng = np.random.default_rng(1)
    n, m = 30, 50
    M = rng.normal(size=(n, n))
    P = M @ M.T + n * np.eye(n)
    q = rng.normal(size=n)
    A = rng.normal(size=(m, n))
    lo, hi = -np.ones(m), np.ones(m)
    s = DenseADMM(eps_abs=1e-6, eps_rel=1e-6, max_iter=4000)
    cold = s.solve(P, q, A, lo, hi)
    warm = DenseADMM(eps_abs=1e-6, eps_rel=1e-6, max_iter=4000).solve(
        P, q, A, lo, hi, warm=(cold.x, cold.y))
    assert cold.converged and warm.converged
    assert warm.iters < cold.iters


@pytest.mark.filterwarnings("ignore::PendingDeprecationWarning")
def test_matches_osqp_on_random_qps():
    osqp = pytest.importorskip('osqp')
    from scipy import sparse
    rng = np.random.default_rng(0)
    for _ in range(10):
        n, m = 40, 70
        M = rng.normal(size=(n, n))
        P = M @ M.T + 0.1 * np.eye(n)
        q = rng.normal(size=n)
        A = rng.normal(size=(m, n))
        lo = -rng.uniform(0.5, 2, m)
        hi = rng.uniform(0.5, 2, m)
        mine = DenseADMM(eps_abs=1e-7, eps_rel=1e-7, max_iter=20000).solve(P, q, A, lo, hi)
        o = osqp.OSQP()
        o.setup(sparse.csc_matrix(np.triu(P)), q, sparse.csc_matrix(A), lo, hi, verbose=False,
                eps_abs=1e-9, eps_rel=1e-9, max_iter=100000, polishing=True)
        ref = o.solve()
        assert mine.converged
        rel = np.linalg.norm(mine.x - ref.x) / max(1.0, np.linalg.norm(ref.x))
        assert rel < 2e-3
