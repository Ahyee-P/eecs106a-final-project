import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
CONFIG_DIR = os.path.join(REPO_ROOT, 'src', 'cc_bringup', 'config')
GEOMETRY_YAML = os.path.join(CONFIG_DIR, 'board_geometry.yaml')
DXF = os.path.join(REPO_ROOT, 'board_single_layer.dxf')

# allow running with plain pytest from a source checkout (no colcon build needed)
_PKG = os.path.abspath(os.path.join(HERE, '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)


@pytest.fixture(scope='session')
def board():
    from cc_board.board import BoardGeometry
    return BoardGeometry.from_yaml(GEOMETRY_YAML)
