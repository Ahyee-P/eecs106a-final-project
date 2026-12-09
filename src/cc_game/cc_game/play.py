"""Play Chinese checkers: on the robot, or in the terminal with no hardware.

    ros2 run cc_game play --sim                 # terminal: you vs the greedy robot, no ROS
    ros2 run cc_game play                       # real robot: MoveBall + ScanBoard
    ros2 run cc_game play --players 4 --robot-seats 1   # skip the player prompts
    ros2 run cc_game play --no-perception       # real robot; you type your moves
    ros2 run cc_game play --resume              # continue a stopped game from a fresh scan
    ros2 run cc_game play --config my_game.yaml # explicit players / seating (see game.yaml)

At start-up it asks for the number of players (2, 3, 4 or 6) and which seats the robot plays.
Colours follow the board's ball set (session_layouts.yaml start_colours); black only with 6.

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
from cc_game.players import PLAYER_COUNTS, multiplayer_cfg, seat_colours, seat_triangles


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


def seat_table(n, first_triangle, start_colours=None):
    tris = seat_triangles(n, first_triangle)
    cols = seat_colours(tris, start_colours)
    rows = []
    for i, (t, c) in enumerate(zip(tris, cols), start=1):
        side = {'tri_150': 'near the robot', 'tri_210': 'near the robot',
                'tri_330': 'far side', 'tri_030': 'far side'}.get(t, 'side')
        rows.append(f'    seat {i}: {c:7s} starts in {t} ({side})')
    return '\n'.join(rows)


def ask_players(cfg, ask=input, say=print, n=None, robot_seats=None):
    """Prompt for the number of players (2, 3, 4 or 6) and the robot's seats.

    Returns a game config with the players filled in (players.multiplayer_cfg). Black balls are
    used only with 6 players.
    """
    first = cfg.get('first_triangle', 'tri_150')
    start_colours = _start_colours()
    while n is None:
        ans = ask(f'number of players {"/".join(map(str, PLAYER_COUNTS))} [2] > ').strip()
        if ans.lower() in ('q', 'quit'):
            raise SystemExit(1)
        if not ans:
            n = 2
        elif ans.isdigit() and int(ans) in PLAYER_COUNTS:
            n = int(ans)
        else:
            say(f'  please type one of {PLAYER_COUNTS} (5 players have no standard seating)')
    say(f'{n} players, in turn order:\n' + seat_table(n, first, start_colours))
    while robot_seats is None:
        ans = ask('which seat(s) does the robot play? e.g. "1" or "1 3"; "none" = humans only '
                  '[1] > ').strip().lower()
        if ans in ('q', 'quit'):
            raise SystemExit(1)
        if not ans:
            robot_seats = [1]
        elif ans in ('none', '0', '-'):
            robot_seats = []
        else:
            parts = ans.replace(',', ' ').split()
            if all(p.isdigit() and 1 <= int(p) <= n for p in parts):
                robot_seats = [int(p) for p in parts]
            else:
                say(f'  seats are numbered 1 to {n}')
    return multiplayer_cfg(cfg, n, robot_seats, start_colours)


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
    ap.add_argument('--robot-seats', type=int, nargs='*',
                    help='seats the robot plays, 1-based (skips that prompt; none = no robot)')
    ap.add_argument('--controller', choices=['default', 'baseline', 'mpc'], default='default',
                    help='MoveBall precision-segment controller')
    ap.add_argument('--log', help='turn log (JSON lines); default bags/games/<time>.jsonl')
    args = ap.parse_args(argv)

    board = load_board()
    cfg = load_game_cfg(args.config)
    if not args.config:
        cfg = ask_players(cfg, n=args.players, robot_seats=args.robot_seats)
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
        print(f'  {p.name:8s} {p.colour:7s} {p.controller:6s} {p.start} -> {p.goal}')
    print(f'turn log: {log}')
    winner = orch.run(resume=args.resume)
    print(render(board, orch.game.state))
    return 0 if winner else 1


if __name__ == '__main__':
    sys.exit(main())
