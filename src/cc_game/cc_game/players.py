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

    @property
    def label(self):
        """How the console names the player: 'green (human)', or 'you (red)'."""
        if self.name == self.colour:
            return f'{self.colour} ({self.controller})'
        return f'{self.name} ({self.colour})'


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


# ---- multiplayer set-up (the prompt in `play`) ----------------------------------------------
PLAYER_COUNTS = (2, 3, 4, 6)
# The board's ball set: which colour starts in which star point (session_layouts.yaml
# `start_colours`; this copy is the fallback). Black sits in tri_090, which no 2/3/4-player
# seating from tri_150 uses.
START_COLOURS = {'tri_090': 'black', 'tri_030': 'white', 'tri_330': 'red',
                 'tri_270': 'yellow', 'tri_210': 'green', 'tri_150': 'blue'}
# Colours handed out, in order, when a seat's own triangle colour cannot be used
SPARE_COLOURS = ('blue', 'red', 'green', 'yellow', 'white', 'black')


def seat_triangles(n, first_triangle='tri_150'):
    """Start triangles of seats 1..n (standard seating, counter-clockwise from the first)."""
    if n not in SEATING:
        raise ConfigError(f'{n} players have no standard seating; choose one of {PLAYER_COUNTS}')
    a0 = int(first_triangle.split('_')[1])
    return [_tri_name(a0 + d) for d in SEATING[n]]


def seat_colours(triangles, start_colours=None):
    """Colour per seat: the colour that starts in that triangle on the real board.

    Black is used only when all six seats are taken: black balls are the hardest for the camera
    (black ball in a black insert), so with fewer players a black seat gets the first spare
    colour instead.
    """
    start_colours = dict(start_colours or START_COLOURS)
    allow_black = len(triangles) == 6
    out = []
    for tri in triangles:
        c = start_colours.get(tri)
        if c is None or c in out or (c == 'black' and not allow_black):
            c = next(s for s in SPARE_COLOURS
                     if s not in out and (allow_black or s != 'black')
                     and s not in [start_colours.get(t) for t in triangles])
        out.append(c)
    return out


def game_colours(n, first_triangle='tri_150', start_colours=None):
    """The colours in play with n players, in turn order."""
    return seat_colours(seat_triangles(n, first_triangle), start_colours)


def multiplayer_cfg(base_cfg, n, robot_seats=(1,), start_colours=None, human_colours=None):
    """A copy of game.yaml's config with n players in standard seating.

    human_colours: the colours humans play; the robot plays every other colour. Players are
    then named by their colour. (Without it, robot_seats: 1-based seat numbers the robot plays,
    players named robot / robot2 ... and human1, human2 ...)
    """
    n = int(n)
    if n not in PLAYER_COUNTS:
        raise ConfigError(f'number of players must be one of {PLAYER_COUNTS}, got {n}')
    first = base_cfg.get('first_triangle', 'tri_150')
    tris = seat_triangles(n, first)
    colours = seat_colours(tris, start_colours)
    if human_colours is not None:
        human_colours = {str(c).lower() for c in human_colours}
        bad = sorted(human_colours - set(colours))
        if bad:
            raise ConfigError(f'{", ".join(bad)} not in a {n}-player game; colours: '
                              f'{", ".join(colours)}')
        players = [{'name': c, 'colour': c, 'controller': 'human' if c in human_colours
                    else 'robot', 'triangle': t} for t, c in zip(tris, colours)]
        cfg = dict(base_cfg)
        cfg['players'] = players
        return cfg
    robot_seats = sorted({int(s) for s in robot_seats})
    if any(not 1 <= s <= n for s in robot_seats):
        raise ConfigError(f'robot seats must be between 1 and {n}, got {robot_seats}')
    players, n_robot, n_human = [], 0, 0
    for seat, (tri, colour) in enumerate(zip(tris, colours), start=1):
        if seat in robot_seats:
            n_robot += 1
            name = 'robot' if n_robot == 1 else f'robot{n_robot}'
            ctrl = 'robot'
        else:
            n_human += 1
            name = 'human' if n - len(robot_seats) == 1 else f'human{n_human}'
            ctrl = 'human'
        players.append({'name': name, 'colour': colour, 'controller': ctrl, 'triangle': tri})
    cfg = dict(base_cfg)
    cfg['players'] = players
    return cfg
