"""Game configuration: who plays, with which colour, from which star point (pure Python).

game.yaml (src/cc_bringup/config):

    first_triangle: tri_150          # seat 1's start triangle for automatic seating
    players:                         # turn order = this list's order
      - {name: robot, colour: blue, controller: robot}
      - {name: you,   colour: red,  controller: human}
      # optional per player: triangle: tri_330   (otherwise standard seating)

Standard seatings (counter-clockwise from first_triangle, in 60-degree steps):
  2 players: 0, 180 deg      (opposite triangles)
  3 players: 0, 120, 240     (alternating)
  4 players: 0, 60, 180, 240 (two opposite pairs)
  6 players: all six
5 players have no standard seating: give every player a `triangle`.
Each player's goal is the triangle opposite their start. The robot may control any number of
seats (0 to all).
"""

from dataclasses import dataclass

COLOURS = ('black', 'white', 'red', 'yellow', 'green', 'blue')
CONTROLLERS = ('robot', 'human')
SEATING = {2: (0, 180), 3: (0, 120, 240), 4: (0, 60, 180, 240), 6: (0, 60, 120, 180, 240, 300)}


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Player:
    name: str
    colour: str
    controller: str
    start: str      # triangle name, e.g. tri_150
    goal: str

    @property
    def is_robot(self):
        return self.controller == 'robot'


def _tri_name(angle):
    return f'tri_{int(angle) % 360:03d}'


def load_players(cfg, board):
    """List of Player in turn order, validated against the board."""
    specs = list(cfg.get('players') or [])
    n = len(specs)
    if not 2 <= n <= 6:
        raise ConfigError(f'need 2 to 6 players, got {n}')
    explicit = [s.get('triangle') for s in specs]
    if all(explicit):
        starts = explicit
    elif any(explicit):
        raise ConfigError('give a triangle for every player or for none (standard seating)')
    else:
        if n not in SEATING:
            raise ConfigError(f'{n} players have no standard seating; give every player a '
                              '`triangle`')
        first = cfg.get('first_triangle', 'tri_150')
        if first not in board.triangles:
            raise ConfigError(f'unknown first_triangle {first}')
        a0 = int(first.split('_')[1])
        starts = [_tri_name(a0 + d) for d in SEATING[n]]
    players = []
    for s, tri in zip(specs, starts):
        if tri not in board.triangles:
            raise ConfigError(f'unknown triangle {tri}')
        colour = s.get('colour')
        if colour not in COLOURS:
            raise ConfigError(f'player {s.get("name")}: colour must be one of {COLOURS}')
        ctrl = s.get('controller', 'robot')
        if ctrl not in CONTROLLERS:
            raise ConfigError(f'player {s.get("name")}: controller must be robot or human')
        players.append(Player(str(s.get('name', colour)), colour, ctrl, tri, board.opposite[tri]))
    for attr in ('colour', 'start', 'name'):
        vals = [getattr(p, attr) for p in players]
        if len(set(vals)) != len(vals):
            raise ConfigError(f'players must have distinct {attr}s: {vals}')
    return players


def start_position(players, board):
    """Every player's 10 balls in their start triangle."""
    return {h: p.colour for p in players for h in board.triangles[p.start]}
