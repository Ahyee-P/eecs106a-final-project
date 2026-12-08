import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
CONFIG_DIR = os.path.join(SRC, 'cc_bringup', 'config')

# allow running with plain pytest from a source checkout (no colcon build needed)
for pkg in ('cc_game', 'cc_tools', 'cc_board'):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)


@pytest.fixture(scope='session')
def board():
    from cc_board.board import BoardGeometry
    return BoardGeometry.from_yaml(os.path.join(CONFIG_DIR, 'board_geometry.yaml'))


@pytest.fixture(scope='session')
def rules(board):
    from cc_game.rules import Rules
    return Rules(board)
