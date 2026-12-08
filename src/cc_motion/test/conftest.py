import os
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
CONFIG_DIR = os.path.join(SRC, 'cc_bringup', 'config')

# allow running with plain pytest from a source checkout (no colcon build needed)
for pkg in ('cc_motion', 'cc_tools', 'cc_board'):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)


def load(name):
    with open(os.path.join(CONFIG_DIR, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='session')
def board():
    from cc_board.board import BoardGeometry
    return BoardGeometry.from_yaml(os.path.join(CONFIG_DIR, 'board_geometry.yaml'))


@pytest.fixture(scope='session')
def planner(board):
    from cc_motion.plan import Planner
    return Planner(board, load('motion.yaml'), load('gripper.yaml'))


@pytest.fixture(scope='session')
def T_board():
    from cc_tools import transforms as tf
    p = load('board_placement.yaml')
    return tf.T_from_xyz_quat(p['translation_m'], p['quaternion_xyzw'])


@pytest.fixture(scope='session')
def scan_pose():
    from cc_tools import transforms as tf
    e = load('named_poses.yaml')['poses']['scan_full']
    return np.array(e['joints_rad']), tf.T_from_xyz_quat(e['tool0_xyz_m'], e['tool0_quat_xyzw'])
