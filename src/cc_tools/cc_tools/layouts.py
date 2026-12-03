"""Known ball layouts for recording labelled perception data (pure Python).

Layouts are defined in cc_bringup/config/session_layouts.yaml and expanded here into a
per-hole ground-truth map {hole_id: colour}. A layout is built from a base layout plus
explicit placements and/or seeded random moves, so a human can go from one recorded
state to the next by following a short move list.

CLI (after sourcing the workspace):
    ros2 run cc_tools layouts --list
    ros2 run cc_tools layouts --show mixed_1 [--ids]
    ros2 run cc_tools layouts --moves mixed_1
"""

import argparse
import random
import sys

import yaml

LETTER = {'black': 'K', 'white': 'W', 'red': 'R', 'yellow': 'Y', 'green': 'G', 'blue': 'B'}


class LayoutError(ValueError):
    pass


def _random_moves(board, state, n, seed, colours):
    """n moves, cycling through colours, each to an empty hole outside the star points.

    Destinations prefer holes next to already-occupied central holes, so the layouts
    contain clusters (balls with many occupied neighbours) as well as isolated balls.
    """
    rng = random.Random(seed)
    in_tri = {h for ids in board.triangles.values() for h in ids}
    centre = [h for h in range(board.num_holes) if h not in in_tri]
    moves = []
    for k in range(n):
        colour = colours[k % len(colours)]
        sources = sorted(h for h, c in state.items() if c == colour)
        if not sources:
            continue
        empty = [h for h in centre if h not in state]
        if not empty:
            break
        clustered = [h for h in empty
                     if any(nb in state and nb not in in_tri for nb in board.neighbours(h))]
        pool = clustered if clustered and rng.random() < 0.6 else empty
        src = rng.choice(sources)
        dst = rng.choice(sorted(pool))
        state[dst] = state.pop(src)
        moves.append((src, dst))
    return moves


def build_layouts(cfg, board):
    """Expand the YAML config into {name: {'state': {hole: colour}, 'moves': [...], ...}}."""
    colours = list(cfg['colours'])
    start = {}
    for tri, colour in cfg['start_colours'].items():
        if tri not in board.triangles:
            raise LayoutError(f'unknown triangle {tri}')
        if colour not in colours:
            raise LayoutError(f'unknown colour {colour}')
        for h in board.triangles[tri]:
            start[h] = colour
    out = {'empty': {'state': {}, 'base': None, 'moves': [], 'note': 'no balls'},
           'start': {'state': dict(start), 'base': None, 'moves': [],
                     'note': 'all 60 balls in their starting triangles'}}
    for spec in cfg.get('layouts', []):
        name = spec['name']
        if name in out:
            raise LayoutError(f'duplicate layout {name}')
        base = spec.get('base', 'empty')
        if base not in out:
            raise LayoutError(f'{name}: base {base} must be defined earlier')
        state = dict(out[base]['state'])
        moves = []
        for src, dst in spec.get('moves', []):
            if src not in state or dst in state:
                raise LayoutError(f'{name}: illegal move {src}->{dst}')
            state[dst] = state.pop(src)
            moves.append((src, dst))
        for hole, colour in (spec.get('place') or {}).items():
            hole = board.check_id(int(hole))
            if colour not in colours:
                raise LayoutError(f'{name}: unknown colour {colour}')
            state[hole] = colour
        for hole in spec.get('remove', []):
            state.pop(int(hole), None)
        if spec.get('random_moves'):
            moves += _random_moves(board, state, int(spec['random_moves']),
                                   int(spec.get('seed', 0)), colours)
        counts = {c: sum(1 for v in state.values() if v == c) for c in colours}
        if any(v > int(cfg.get('balls_per_colour', 10)) for v in counts.values()):
            raise LayoutError(f'{name}: more balls of one colour than available: {counts}')
        out[name] = {'state': state, 'base': base, 'moves': moves, 'note': spec.get('note', '')}
    return out


def render_ascii(board, state, show_ids=False):
    """Text picture of the board (+y up). Letters: K W R Y G B, '.' = empty."""
    half = board.pitch / 2.0
    rows = {}
    for h in range(board.num_holes):
        x, y = board.xy[h]
        rows.setdefault(round(-y / (board.pitch * 0.8660254)), []).append(
            (int(round(x / half)), h))
    cell = 4 if show_ids else 2
    xmin = min(c for r in rows.values() for c, _ in r)
    lines = []
    for r in sorted(rows):
        buf = [' '] * ((max(c for c, _ in rows[r]) - xmin + 1) * cell)
        for c, h in rows[r]:
            if show_ids:
                tok = f'{h:>3}' + (LETTER.get(state.get(h), '.') if state.get(h) else '.')
            else:
                tok = LETTER.get(state.get(h), '.') + ' '
            pos = (c - xmin) * cell
            buf[pos:pos + len(tok)] = tok
        lines.append(''.join(buf).rstrip())
    return '\n'.join(lines)


def labels_dict(state, num_holes):
    return {h: state.get(h, 'empty') for h in range(num_holes)}


def main(argv=None):
    from cc_tools.paths import config_path, load_board

    p = argparse.ArgumentParser(description='Ball layouts for labelled recordings.')
    p.add_argument('--config', default=None, help='session_layouts.yaml (default: repo config)')
    p.add_argument('--list', action='store_true')
    p.add_argument('--show', metavar='NAME')
    p.add_argument('--moves', metavar='NAME', help='print the moves from its base layout')
    p.add_argument('--ids', action='store_true', help='show hole ids in the picture')
    args = p.parse_args(argv)

    board = load_board()
    with open(args.config or config_path('session_layouts.yaml'), encoding='utf-8') as f:
        layouts = build_layouts(yaml.safe_load(f), board)
    if args.list or not (args.show or args.moves):
        for name, L in layouts.items():
            print(f'{name:12s} balls={len(L["state"]):2d}  base={L["base"]}  '
                  f'moves={len(L["moves"]):2d}  {L["note"]}')
        return 0
    name = args.show or args.moves
    if name not in layouts:
        print(f'unknown layout {name}; use --list', file=sys.stderr)
        return 1
    L = layouts[name]
    if args.moves:
        print(f'From layout "{L["base"]}" to "{name}" ({len(L["moves"])} moves):')
        for i, (a, b) in enumerate(L['moves'], 1):
            print(f'  {i:2d}. hole {a:3d} -> hole {b:3d}   ({L["state"][b]})')
        if L['moves'] == [] and L['base'] is not None:
            print('  (no moves: placements only, see --show)')
    print(f'\nLayout "{name}"  (K=black W=white R=red Y=yellow G=green B=blue  .=empty)')
    print('Orientation: hole 0 at the top; the 1-dot tag (slot 1, board +x) is on the RIGHT.')
    print(render_ascii(board, L['state'], show_ids=args.ids))
    return 0


if __name__ == '__main__':
    sys.exit(main())
