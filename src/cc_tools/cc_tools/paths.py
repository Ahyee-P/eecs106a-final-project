"""Locate the repo / config directory and read or write config YAML.

Tools that WRITE results (camera_extrinsics.yaml, named_poses.yaml, board_placement.yaml)
write into the SOURCE tree src/cc_bringup/config so the results can be committed. The repo
root is found from $CC_WS, else by walking up from the current directory, so run the tools
from inside the workspace (normally ~/ros_workspaces/eecs106a-final-project).
"""

import datetime
import os

import yaml

MARKER = os.path.join('src', 'cc_bringup', 'config')


def repo_root(required=True):
    cand = os.environ.get('CC_WS')
    if cand and os.path.isdir(os.path.join(cand, MARKER)):
        return os.path.abspath(cand)
    d = os.path.abspath(os.getcwd())
    while True:
        if os.path.isdir(os.path.join(d, MARKER)):
            return d
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    try:  # --symlink-install: installed config files are symlinks into the source tree
        from ament_index_python.packages import get_package_share_directory
        real = os.path.realpath(os.path.join(get_package_share_directory('cc_bringup'),
                                             'config', 'board_geometry.yaml'))
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(real))))
        if os.path.isdir(os.path.join(root, MARKER)):
            return root
    except Exception:  # noqa: BLE001 - no ROS / package not built
        pass
    d = os.path.dirname(os.path.realpath(__file__))
    while True:  # source checkout (tests) or symlink-install pointing into the source tree
        if os.path.isdir(os.path.join(d, MARKER)):
            return d
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    if required:
        raise RuntimeError('cannot find the repo (src/cc_bringup/config). cd into the workspace '
                           '(e.g. ~/ros_workspaces/eecs106a-final-project) or set CC_WS.')
    return None


def config_dir():
    root = repo_root(required=False)
    if root:
        return os.path.join(root, MARKER)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('cc_bringup'), 'config')


def config_path(name):
    return os.path.join(config_dir(), name)


def load_yaml(name, default=None):
    path = config_path(name)
    if not os.path.exists(path):
        if default is not None:
            return default
        raise FileNotFoundError(path)
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def save_yaml(name, data, header=''):
    """Write a config file in the source tree (keeps a .bak of the previous version)."""
    path = os.path.join(repo_root(), MARKER, name)
    if os.path.exists(path):
        os.replace(path, path + '.bak')
    with open(path, 'w', encoding='utf-8') as f:
        if header:
            for line in header.strip('\n').splitlines():
                f.write(f'# {line}\n' if line else '#\n')
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None, width=100)
    return path


def load_board():
    from cc_board.board import BoardGeometry
    return BoardGeometry.from_yaml(config_path('board_geometry.yaml'))


def data_dir(session):
    """Where recordings go: <repo>/bags/<session> (git-ignored)."""
    root = repo_root(required=False) or os.path.expanduser('~')
    d = os.path.join(root, 'bags', session)
    os.makedirs(d, exist_ok=True)
    return d


def timestamp():
    return datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
