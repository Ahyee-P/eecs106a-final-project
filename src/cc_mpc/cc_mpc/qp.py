"""Dense convex QP solver: the OSQP ADMM iteration, written for small dense problems (numpy).

    minimize    1/2 x' P x + q' x
    subject to  l <= A x <= u          (l = -inf / u = +inf allowed; l = u for equalities)

Why our own: the MPC QP is small and dense (~160 variables, ~460 rows), the lab container
may not have OSQP installed, and the solver is part of the graded design. The algorithm is
OSQP's (Stellato et al., "OSQP: an operator splitting solver for quadratic programs", 2020):

    (P + sigma I + A' R A) x~ = sigma x - q + A' (R z - y)          (one cached factorisation)
    z~ = A x~
    x  = alpha x~ + (1 - alpha) x
    z+ = clip(alpha z~ + (1 - alpha) z + y / rho, l, u)
    y  = y + rho (alpha z~ + (1 - alpha) z - z+)

with per-row rho (x1000 on equality rows), row equilibration (each row of A scaled to unit
norm), warm starting from the previous solution, adaptive rho (refactorise only when it
changes by more than 5x) and OSQP's residual-based termination. It is cross-checked against
OSQP itself in the tests.
"""

from dataclasses import dataclass

import numpy as np

try:   # imported here, not on the first solve: the import alone takes ~0.4 s
    from scipy.linalg import cho_factor, cho_solve
except ImportError:  # pragma: no cover - the lab container has scipy; keep a fallback
    cho_factor = cho_solve = None

INF = 1e20


@dataclass
class Result:
    x: np.ndarray
    y: np.ndarray
    iters: int
    converged: bool
    r_prim: float
    r_dual: float
    obj: float


class DenseADMM:
    def __init__(self, sigma=1e-6, alpha=1.6, rho=0.1, eps_abs=1e-5, eps_rel=1e-4,
                 max_iter=400, check_every=10, adaptive_rho=True):
        self.sigma, self.alpha, self.rho0 = sigma, alpha, rho
        self.eps_abs, self.eps_rel = eps_abs, eps_rel
        self.max_iter, self.check_every = int(max_iter), int(check_every)
        self.adaptive = adaptive_rho
        self.rho = rho
        self.ws = None            # (x, z, y) warm start (unscaled y)

    def solve(self, P, q, A, lo, hi, warm=None):
        """Solve; `warm` = (x, y) guess (e.g. the shifted previous solution) or None."""
        P = np.asarray(P, float)
        q = np.asarray(q, float)
        A = np.asarray(A, float)
        n, m = P.shape[0], A.shape[0]
        # row equilibration: unit-norm rows of A (bounds scaled with them)
        s = np.linalg.norm(A, axis=1)
        s[s < 1e-12] = 1.0
        D = 1.0 / s
        As = A * D[:, None]
        ls = np.where(lo <= -INF, -INF, lo * D)
        us = np.where(hi >= INF, INF, hi * D)
        eq = np.abs(us - ls) < 1e-9
        rho = self.rho
        rvec = np.where(eq, 1e3 * rho, rho)
        M = self._factor(P, As, rvec)
        if warm is not None and warm[0] is not None:
            x = np.asarray(warm[0], float).copy()
            y = np.asarray(warm[1], float) * s if warm[1] is not None else np.zeros(m)
        else:
            x, y = np.zeros(n), np.zeros(m)
        z = np.clip(As @ x, ls, us)
        a = self.alpha
        converged = False
        it = 0
        rp = rd = np.inf
        for it in range(1, self.max_iter + 1):
            xt = M(self.sigma * x - q + As.T @ (rvec * z - y))
            zt = As @ xt
            x = a * xt + (1 - a) * x
            zr = a * zt + (1 - a) * z
            z_new = np.clip(zr + y / rvec, ls, us)
            y = y + rvec * (zr - z_new)
            z = z_new
            if it % self.check_every == 0 or it == self.max_iter:
                Ax, Px, Aty = As @ x, P @ x, As.T @ y
                rp = np.max(np.abs(Ax - z)) if m else 0.0
                rd = np.max(np.abs(Px + q + Aty))
                ep = self.eps_abs + self.eps_rel * max(np.max(np.abs(Ax)) if m else 0,
                                                       np.max(np.abs(z)) if m else 0)
                ed = self.eps_abs + self.eps_rel * max(np.max(np.abs(Px)), np.max(np.abs(Aty)),
                                                       np.max(np.abs(q)))
                if rp <= ep and rd <= ed:
                    converged = True
                    break
                if self.adaptive and m:
                    num = rp / max(np.max(np.abs(Ax)), np.max(np.abs(z)), 1e-10)
                    den = rd / max(np.max(np.abs(Px)), np.max(np.abs(Aty)), np.max(np.abs(q)),
                                   1e-10)
                    new = float(np.clip(rho * np.sqrt(num / max(den, 1e-10)), 1e-6, 1e6))
                    if new > 5 * rho or new < rho / 5:
                        rho = new
                        rvec = np.where(eq, 1e3 * rho, rho)
                        M = self._factor(P, As, rvec)
        self.rho = rho
        y_unscaled = y * D
        return Result(x, y_unscaled, it, converged, float(rp), float(rd),
                      float(0.5 * x @ P @ x + q @ x))

    def _factor(self, P, As, rvec):
        """Factorise the (positive definite) KKT-reduced matrix; returns a solve function."""
        K = P + self.sigma * np.eye(P.shape[0]) + As.T @ (rvec[:, None] * As)
        if cho_factor is not None:
            c = cho_factor(K, check_finite=False)
            return lambda b: cho_solve(c, b, check_finite=False)
        Ki = np.linalg.inv(K)      # no scipy: explicit inverse (slower to build, same result)
        return lambda b: Ki @ b
