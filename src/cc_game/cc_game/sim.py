"""Headless greedy-vs-greedy games: do they terminate, and how long are they?

    ros2 run cc_game simulate --players 2 3 4 6 --games 20
    # without ROS, from the repo root:
    PYTHONPATH=src/cc_board:src/cc_game python3 -m cc_game.sim
"""

import argparse
import statistics
import sys

from cc_game.engine import Game
from cc_game.players import seat_colours, seat_triangles


def all_robot_cfg(n, first='tri_150', rules=None, seed=0):
    """n greedy players in standard seating, with the board's colours (black only for 6)."""
    tris = seat_triangles(n, first)
    return {'first_triangle': first, 'seed': seed, 'rules': rules or {},
            'players': [{'name': f'p{i + 1}', 'colour': c, 'controller': 'robot'}
                        for i, c in enumerate(seat_colours(tris))]}


def run_game(board, cfg):
    g = Game(board, cfg)
    passes = 0
    while not g.over:
        path = g.robot_move()
        if path is None:
            g.pass_turn()
            passes += 1
            if passes > 2 * len(g.players):
                break
            continue
        passes = 0
        g.play(path)
    return g


def simulate(board, counts=(2, 3, 4, 6), games=10, rules=None):
    out = {}
    for n in counts:
        lengths, wins, unfinished = [], {}, 0
        for s in range(games):
            g = run_game(board, all_robot_cfg(n, rules=rules, seed=s))
            if g.winner is None:
                unfinished += 1
            else:
                wins[g.winner.name] = wins.get(g.winner.name, 0) + 1
                lengths.append(g.turn)
        out[n] = {'games': games, 'finished': games - unfinished, 'unfinished': unfinished,
                  'mean_moves': statistics.mean(lengths) if lengths else None,
                  'max_moves': max(lengths) if lengths else None,
                  'mean_moves_per_player': (statistics.mean(lengths) / n) if lengths else None,
                  'wins': wins}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--players', type=int, nargs='+', default=[2, 3, 4, 6])
    ap.add_argument('--games', type=int, default=10)
    ap.add_argument('--allow-leaving-goal', action='store_true')
    args = ap.parse_args(argv)
    from cc_game.config import load_board
    board = load_board()
    res = simulate(board, args.players, args.games,
                   {'pieces_stay_in_goal': not args.allow_leaving_goal})
    for n, r in res.items():
        print(f"{n} players: {r['finished']}/{r['games']} finished, mean {r['mean_moves']} moves "
              f"({r['mean_moves_per_player']} per player), max {r['max_moves']}, wins {r['wins']}")
    return 0 if all(r['unfinished'] == 0 for r in res.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
