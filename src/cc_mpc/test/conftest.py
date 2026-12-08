import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))

# allow running with plain pytest from a source checkout (no colcon build needed)
for pkg in ('cc_mpc', 'cc_motion', 'cc_tools', 'cc_board'):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
