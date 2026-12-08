"""Play Chinese checkers: on the robot, or in the terminal with no hardware.

    ros2 run cc_game play --sim                 # terminal: you vs the greedy robot, no ROS
    ros2 run cc_game play                       # real robot: MoveBall + ScanBoard
    ros2 run cc_game play --no-perception       # real robot; you type your moves
    ros2 run cc_game play --resume              # continue a stopped game from a fresh scan
    ros2 run cc_game play --config my_game.yaml # other players / seating (see game.yaml)

At any prompt: q = stop safely. A human move is made on the board and confirmed with Enter
(the robot scans and works out what changed), or typed as "from to" (hole ids, see
`ros2 run cc_tools layouts --show empty --ids`). Hints: type "hint".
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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', action='store_true', help='no robot: simulated arm and board')
    ap.add_argument('--no-perception', action='store_true', help='type human moves; no scans')
    ap.add_argument('--resume', action='store_true', help='start from a fresh scan')
    ap.add_argument('--config', help='game YAML (default: config/game.yaml)')
    ap.add_argument('--controller', choices=['default', 'baseline', 'mpc'], default='default',
                    help='MoveBall precision-segment controller')
    ap.add_argument('--log', help='turn log (JSON lines); default bags/games/<time>.jsonl')
    args = ap.parse_args(argv)

    board = load_board()
    cfg = load_game_cfg(args.config)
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
