"""Greedy one-ply robot player (deliberately simple: no lookahead, no search).

Scoring, for a move of one piece from a to b (hex distances in steps):

    progress = dist(a, tip) - dist(b, tip)        tip = the goal triangle's tip hole

The tip distance is a fixed potential: every forward move lowers the sum over all pieces, so
forward moves alone can never cycle. (Measuring towards "the deepest empty goal hole" instead
looked natural but made players oscillate: once the tip is filled the target jumps, and moving
the tip piece back out scores as progress.)

The move with the largest key wins, comparing in order:
  1. progress class: forward (> 0) beats sideways (= 0) beats backward (< 0). A sideways move
     of a piece already in the goal ranks below other sideways moves (it only opens another
     goal hole). A backward move is only chosen when nothing else exists (anti-stall rule);
  2. progress itself (more steps gained is better);
  3. endgame: the move ends inside the goal triangle coming from outside (fills a goal hole);
  4. endgame: how much closer a piece outside the goal gets to the nearest EMPTY goal hole
     (steers sideways moves toward the holes that are still open);
  5. the moved piece is the rearmost one (largest dist(a, tip)): keeps the group together;
  6. not undoing this player's previous move;
  7. a seeded random number (deterministic for a given seed and position).
"""

import random
import zlib


def goal_tip(rules, goal):
    return next(t['tip_hole_id'] for t in rules.board.data['triangles'] if t['name'] == goal)


def _dist_to_set(rules, h, holes):
    return min((rules.distance(h, g) for g in holes), default=0)


def score_moves(rules, state, colour, goal, last_move=None, rng=None):
    """[(key, path)] for every legal move, best first. key is the tuple described above."""
    rng = rng or random.Random(0)
    tip = goal_tip(rules, goal)
    goal_holes = rules.triangles[goal]
    empty_goal = [h for h in goal_holes if h not in state]
    out = []
    for path in rules.legal_moves(state, colour, goal):
        a, b = path[0], path[-1]
        da, db = rules.distance(a, tip), rules.distance(b, tip)
        progress = da - db
        inside = a in goal_holes
        if progress > 0:
            cls = 3
        elif progress == 0:
            cls = 1 if inside else 2      # shuffling inside the goal only opens another hole
        else:
            cls = 0
        fills = int(b in goal_holes and not inside)
        open_progress = 0 if inside else (_dist_to_set(rules, a, empty_goal)
                                          - _dist_to_set(rules, b, empty_goal))
        undo = int(last_move is not None and a == last_move[-1] and b == last_move[0])
        key = (cls, progress, fills, open_progress, da, -undo, rng.random())
        out.append((key, path))
    out.sort(key=lambda kp: kp[0], reverse=True)
    return out


def choose_move(rules, state, colour, goal, last_move=None, seed=0):
    """Best move (path) for this player, or None if it has no legal move."""
    key = repr((seed, sorted(state.items()))).encode()
    scored = score_moves(rules, state, colour, goal, last_move, random.Random(zlib.crc32(key)))
    return scored[0][1] if scored else None


def explain(rules, state, colour, goal, top=5, last_move=None):
    """Human-readable ranking (for the CLI / presentation)."""
    lines = [f'{colour}: goal {goal}, tip hole {goal_tip(rules, goal)}']
    for key, path in score_moves(rules, state, colour, goal, last_move)[:top]:
        lines.append(f'  {path[0]:3d} -> {path[-1]:3d}  progress {key[1]:+d}  fills_goal '
                     f'{key[2]}  toward_open {key[3]:+d}  rear_dist {key[4]}  via {path}')
    return '\n'.join(lines)
