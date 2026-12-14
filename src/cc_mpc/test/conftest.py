import os
import sys

# One BLAS thread, as game.launch.py gives mpc_controller. The QP is small and dense:
# multi-threaded BLAS makes it ~20x slower on a many-core machine (176 ms vs 8 ms on the
# lab PC) and fails the solve-time checks. Must be set before numpy is imported.
for var in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(var, '1')

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))

# allow running with plain pytest from a source checkout (no colcon build needed)
for pkg in ('cc_mpc', 'cc_motion', 'cc_tools', 'cc_board'):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
