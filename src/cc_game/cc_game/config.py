"""Config / board loading for cc_game (repo config dir, found like the other packages)."""

from cc_tools import paths


def load_board():
    return paths.load_board()


def load_game_cfg(path=None):
    if path:
        import yaml
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    return paths.load_yaml('game.yaml')
