"""Play Chinese checkers: on the robot, or in the terminal with no hardware.

    ros2 run cc_game play --sim                 # terminal: you vs the greedy robot, no ROS
    ros2 run cc_game play                       # real robot: MoveBall + ScanBoard
    ros2 run cc_game play --players 4 --humans red green   # skip the set-up questions
    ros2 run cc_game play --no-perception       # real robot; you type your moves
    ros2 run cc_game play --resume              # continue a stopped game from a fresh scan
    ros2 run cc_game play --config my_game.yaml # explicit players / seating (see game.yaml)

At start-up it asks for the total number of players (2, 3, 4 or 6), then which colours are
human-controlled ("none" = the robot plays every colour), prints who controls which colour and
waits for "go". Colours follow the board's ball set (session_layouts.yaml start_colours);
black only with 6 players.

At any prompt: q = stop safely. A human move is made on the board and confirmed with Enter
(the robot scans and works out what changed), or typed as "from to" (hole ids, see
`ros2 run cc_tools layouts --show empty --ids`) and the robot makes it. An illegal move is
reported; put it right, or type "force" to let it stand. Hints: type "hint".
Without ROS, from the repo root:
    PYTHONPATH=src/cc_board:src/cc_tools:src/cc_game python3 -m cc_game.play --sim
"""

import argparse
import os
import sys

from cc_game import greedy
from cc_game.backends import SimBackend
from cc_game.config import load_board, load_game_cfg
from cc_game.orchestrator import Orchestrator
from cc_game.players import (PLAYER_COUNTS, game_colours, multiplayer_cfg, seat_colours,
                             seat_triangles)


def render(board, state):
    from cc_tools.layouts import render_ascii
    return render_ascii(board, state, show_ids=True)


class HintingOrchestrator(Orchestrator):
    """Prints the board before each turn and answers "hint" at the prompts."""

    def _ask(self, prompt):
        while True:
            ans = super()._ask(prompt)
            if ans.lower() == 'hint':
                p = self.game.current
                self.b.say(greedy.explain(self.game.rules, self.game.state, p.colour, p.goal))
                continue
            if ans.lower() == 'board':
                self.b.say(render(self.game.board, self.game.state))
                continue
            return ans

    def human_turn(self, p):
        self.b.say('\n' + render(self.game.board, self.game.state))
        return super().human_turn(p)


def _start_colours():
    """The board's colour per star point (session_layouts.yaml), or the built-in copy."""
    from cc_tools import paths
    try:
        return dict(paths.load_yaml('session_layouts.yaml').get('start_colours') or {}) or None
    except (FileNotFoundError, OSError, AttributeError):
        return None


SIDE = {'tri_150': 'near the robot', 'tri_210': 'near the robot', 'tri_330': 'far side',
        'tri_030': 'far side', 'tri_090': 'left side', 'tri_270': 'right side'}


def colour_table(n, first_triangle, start_colours=None):
    """One line per colour in play, in turn order: where its balls start."""
    tris = seat_triangles(n, first_triangle)
    cols = seat_colours(tris, start_colours)
    rows = [f'    {c:7s} starts in {t} ({SIDE.get(t, "side")})' for t, c in zip(tris, cols)]
    return '\n'.join(rows)


def parse_colours(text, allowed):
    """'red, Green' -> ['red', 'green']; 'none' -> []; None if invalid (with the reason)."""
    t = text.strip().lower()
    if t in ('none', 'no', '-', '0'):
        return [], ''
    parts = [x for x in t.replace(',', ' ').split() if x != 'and']
    if not parts:
        return None, 'type at least one colour, or "none"'
    bad = [x for x in parts if x not in allowed]
    if bad:
        return None, f'{", ".join(bad)} is not in this game; choose from {", ".join(allowed)}'
    return sorted(set(parts), key=allowed.index), ''


def summary(n, colours, humans):
    robots = [c for c in colours if c not in humans]
    return (f'\n  {n} players (turn order: {", ".join(colours)})\n'
            f'  human-controlled: {", ".join(humans) if humans else "none"}\n'
            f'  robot-controlled: {", ".join(robots) if robots else "none"}\n')


def ask_players(cfg, ask=input, say=print, n=None, humans=None, confirm=True):
    """Set up the players before the game starts.

    1. the number of players (2, 3, 4 or 6);
    2. which colours are human-controlled (one or more of the colours in play, or "none":
       the robot plays every colour); every other colour is robot-controlled;
    3. a summary, then the operator types "go" to start ("back" = choose again).
    n / humans (a list of colour words, e.g. ['red', 'green'] or ['none']) skip their
    question (command-line flags); confirm=False skips "go".
    Black is in play only with 6 players. Returns the game config (players.multiplayer_cfg).
    """
    first = cfg.get('first_triangle', 'tri_150')
    start_colours = _start_colours()
    fixed_n, fixed_humans = n, humans

    def answer(prompt):
        a = ask(prompt).strip()
        if a.lower() in ('q', 'quit'):
            raise SystemExit(1)
        return a

    while True:
        n, humans = fixed_n, fixed_humans
        while n is None:
            a = answer(f'total number of players ({", ".join(map(str, PLAYER_COUNTS))}) > ')
            if a.isdigit() and int(a) in PLAYER_COUNTS:
                n = int(a)
            else:
                say(f'  please type {", ".join(map(str, PLAYER_COUNTS))} '
                    '(5 players have no standard seating)')
        colours = game_colours(n, first, start_colours)
        if humans is not None:                       # from the command line: check it now
            humans, why = parse_colours(' '.join(humans), colours)
            if humans is None:
                say(f'  --humans: {why}')
        if humans is None:
            table = colour_table(n, first, start_colours)
            say(f'\n{n} players. The colours in this game:\n{table}')
        while humans is None:
            a = answer(f'which colour(s) are human-controlled? one or more of '
                       f'{", ".join(colours)}, or "none" (the robot plays every colour) > ')
            humans, why = parse_colours(a, colours)
            if humans is None:
                say(f'  {why}')
        humans = [c for c in colours if c in set(humans)]
        cfg_out = multiplayer_cfg(cfg, n, start_colours=start_colours, human_colours=humans)
        say(summary(n, colours, humans))
        if not confirm:
            return cfg_out
        while True:
            a = answer('type "go" to start the game, "back" to choose again, or "q" to quit > ')
            if a.lower() in ('go', 'g', 'start'):
                return cfg_out
            if a.lower() in ('back', 'b', 'change'):
                break
            say('  type "go", "back" or "q"')
        if fixed_n is not None and fixed_humans is not None:
            fixed_humans = None              # "back" with everything on the command line


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', action='store_true', help='no robot: simulated arm and board')
    ap.add_argument('--no-perception', action='store_true', help='type human moves; no scans')
    ap.add_argument('--resume', action='store_true', help='start from a fresh scan')
    ap.add_argument('--config', help='game YAML with an explicit `players` list; skips the '
                    'player prompt (default: config/game.yaml, asking for the players)')
    ap.add_argument('--players', type=int, choices=PLAYER_COUNTS,
                    help='number of players (skips that prompt)')
    ap.add_argument('--humans', nargs='+', metavar='COLOUR',
                    help='human-controlled colours, or "none" (skips that prompt)')
    ap.add_argument('--yes', action='store_true',
                    help='start without the "go" confirmation (scripts)')
    ap.add_argument('--controller', choices=['default', 'baseline', 'mpc'], default='default',
                    help='MoveBall precision-segment controller')
    ap.add_argument('--log', help='turn log (JSON lines); default bags/games/<time>.jsonl')
    args = ap.parse_args(argv)

    board = load_board()
    cfg = load_game_cfg(args.config)
    if not args.config:
        cfg = ask_players(cfg, n=args.players, humans=args.humans, confirm=not args.yes)
    from cc_tools import paths
    log = args.log or os.path.join(paths.data_dir('games'), f'game_{paths.timestamp()}.jsonl')
    if args.sim:
        from cc_game.players import load_players, start_position
        truth = start_position(load_players(cfg, board), board)
        backend = SimBackend(truth, perception=not args.no_perception)
    else:
        from cc_game.backends import RosBackend
        o = cfg.get('orchestrator') or {}
        backend = RosBackend(perception=not args.no_perception,
                             scan_frames=int(o.get('scan_frames', 0)),
                             controller={'default': 0, 'baseline': 1, 'mpc': 2}[args.controller],
                             home_pose=o.get('home_pose', 'scan_full'))
    orch = HintingOrchestrator(board, cfg, backend, log_path=log)
    for p in orch.game.players:
        print(f'  {p.label:22s} {p.start} -> {p.goal}')
    print(f'turn log: {log}')
    winner = orch.run(resume=args.resume)
    print(render(board, orch.game.state))
    return 0 if winner else 1


if __name__ == '__main__':
    sys.exit(main())
