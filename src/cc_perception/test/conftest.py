import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
REPO = os.path.dirname(SRC)
CONFIG_DIR = os.path.join(SRC, 'cc_bringup', 'config')
FRAMES = os.path.join(REPO, 'bags', 'session1_frames')

# allow running with plain pytest from a source checkout (no colcon build needed)
for pkg in ('cc_perception', 'cc_registration', 'cc_tools', 'cc_board'):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)


@pytest.fixture(scope='session')
def board():
    from cc_board.board import BoardGeometry
    return BoardGeometry.from_yaml(os.path.join(CONFIG_DIR, 'board_geometry.yaml'))
