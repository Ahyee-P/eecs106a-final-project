"""Chinese-checkers rules on the board graph from board_geometry.yaml (pure Python, no ROS).

A position is a dict {hole_id: colour} holding only the occupied holes, the same format the
layouts (cc_tools.layouts) and perception use. A move is a list of hole ids
[start, ..., end]: one step to an adjacent empty hole, or a chain of jumps. Physically only the
start and end holes matter (MoveBall(start, end)).

Rules implemented
  * step: to any adjacent empty hole (6 hex directions);
  * jump: over ONE adjacent occupied hole (any colour) into the empty hole directly beyond;
    jumps can be chained in one turn, never revisiting a hole within the chain; a step cannot
    be followed by anything;
  * optional `pieces_stay_in_goal`: a piece that is in its goal triangle may not leave it
    (keeps the endgame from oscillating);
  * win: every hole of the goal triangle is occupied and at least one of them by the player.
    This is the standard anti-spoiling rule: an opponent parked in your goal does not stop
    you from winning once all the remaining goal holes are yours.
"""

from collections import deque

from cc_board.board import AXIAL_DIRECTIONS


class Rules:
    """Move generation and win detection for one board."""

    def __init__(self, board, pieces_stay_in_goal=True):
        self.board = board
        self.n = board.num_holes
        self.pieces_stay_in_goal = bool(pieces_stay_in_goal)
        # step[h][d] = neighbour in direction d (or None); jump[h][d] = hole two steps away
        self.step = []
        self.jump = []
        for h in range(self.n):
            q, r = board.axial[h]
            self.step.append([board.id_from_axial(q + dq, r + dr) for dq, dr in AXIAL_DIRECTIONS])
            self.jump.append([board.id_from_axial(q + 2 * dq, r + 2 * dr)
                              for dq, dr in AXIAL_DIRECTIONS])
        self.triangles = {k: frozenset(v) for k, v in board.triangles.items()}
        self.opposite = dict(board.opposite)

    # ---- geometry --------------------------------------------------------------------------
    def distance(self, a, b):
        """Hex (cube) distance between two holes, in steps."""
        qa, ra, sa = self.board.cube(a)
        qb, rb, sb = self.board.cube(b)
        return max(abs(qa - qb), abs(ra - rb), abs(sa - sb))

    def neighbours(self, h):
        return [n for n in self.step[h] if n is not None]

    # ---- moves -----------------------------------------------------------------------------
    def jump_paths(self, state, start):
        """{end: path} for every hole reachable from `start` by a chain of >= 1 jumps.

        Breadth-first, so each end hole gets a shortest chain. `start` itself is treated as
        empty while jumping (the piece has left it), and is never a valid end.
        """
        occupied = set(state)
        occupied.discard(start)
        paths = {start: [start]}
        todo = deque([start])
        while todo:
            h = todo.popleft()
            for d in range(6):
                over, land = self.step[h][d], self.jump[h][d]
                if over is None or land is None:
                    continue
                if over in occupied and land not in occupied and land not in paths:
                    paths[land] = paths[h] + [land]
                    todo.append(land)
        del paths[start]
        return paths

    def piece_moves(self, state, start, goal=None):
        """{end: path} of all legal moves of the piece on `start`.

        goal: the mover's goal triangle name, needed for `pieces_stay_in_goal`.
        """
        if start not in state:
            return {}
        moves = {n: [start, n] for n in self.neighbours(start) if n not in state}
        for end, path in self.jump_paths(state, start).items():
            moves.setdefault(end, path)   # a step is the shorter description of the same move
        if self.pieces_stay_in_goal and goal is not None and start in self.triangles[goal]:
            moves = {e: p for e, p in moves.items() if e in self.triangles[goal]}
        return moves

    def legal_moves(self, state, colour, goal=None):
        """All legal moves of one player: list of paths, sorted for determinism."""
        out = []
        for h in sorted(h for h, c in state.items() if c == colour):
            out.extend(p for _, p in sorted(self.piece_moves(state, h, goal).items()))
        return out

    def is_legal(self, state, colour, path, goal=None):
        """(ok, reason) for a full path or a [start, end] pair."""
        if len(path) < 2:
            return False, 'a move needs at least a start and an end hole'
        start, end = path[0], path[-1]
        for h in path:
            if not 0 <= h < self.n:
                return False, f'hole {h} does not exist'
        if state.get(start) != colour:
            return False, f'hole {start} does not hold a {colour} ball'
        if end in state:
            return False, f'hole {end} is not empty'
        moves = self.piece_moves(state, start, goal)
        if end not in moves:
            if (self.pieces_stay_in_goal and goal is not None
                    and start in self.triangles[goal]):
                return False, f'{start} -> {end}: a piece in its goal triangle must stay there'
            return False, f'{start} -> {end} is neither a step nor a jump chain'
        if len(path) > 2 and not self._valid_chain(state, path):
            return False, f'path {path} is not a valid jump chain'
        return True, ''

    def _valid_chain(self, state, path):
        occupied = set(state)
        occupied.discard(path[0])
        if len(path) == 2:
            return path[1] in self.neighbours(path[0]) or self._is_jump(occupied, *path)
        seen = {path[0]}
        for a, b in zip(path, path[1:]):
            if b in seen or not self._is_jump(occupied, a, b):
                return False
            seen.add(b)
        return True

    def _is_jump(self, occupied, a, b):
        for d in range(6):
            if self.jump[a][d] == b:
                return self.step[a][d] in occupied and b not in occupied
        return False

    # ---- state -----------------------------------------------------------------------------
    @staticmethod
    def apply(state, path):
        """New position after moving the ball on path[0] to path[-1]."""
        new = dict(state)
        new[path[-1]] = new.pop(path[0])
        return new

    def has_won(self, state, colour, goal):
        holes = self.triangles[goal]
        return (all(h in state for h in holes)
                and any(state[h] == colour for h in holes))

    @staticmethod
    def detect_move(before, after):
        """Which single ball moved between two positions? Returns ((a, b, colour) or None, why).

        Exactly one hole must have emptied and one empty hole filled, with the same colour, and
        nothing else may have changed. Legality is NOT checked (see is_legal): a detected move
        can be illegal, and the caller decides what to do with it.
        """
        removed = [h for h in before if h not in after or after[h] != before[h]]
        added = [h for h in after if h not in before or before[h] != after[h]]
        if not removed and not added:
            return None, 'no change on the board'
        recoloured = sorted(h for h in removed if h in after)
        if recoloured:
            return None, (f'holes {recoloured} changed colour '
                          f'({", ".join(f"{h}: {before[h]} -> {after[h]}" for h in recoloured)}; '
                          'a misread, or balls were swapped)')
        if len(removed) != 1 or len(added) != 1:
            return None, (f'expected one ball to move; balls left {sorted(removed)} and '
                          f'appeared in {sorted(added)}')
        a, b = removed[0], added[0]
        if before[a] != after[b]:
            return None, (f'a {before[a]} ball left {a} but a {after[b]} ball appeared in {b} '
                          '(a misread?)')
        return (a, b, before[a]), 'ok'

    def infer_move(self, before, after, colour, goal=None):
        """What did `colour` do between two scans? Returns (path or None, message).

        Exactly one ball of that colour must have left a hole and one must have appeared in
        an empty hole; nothing else may have changed; the move must be legal.
        """
        mv, why = self.detect_move(before, after)
        if mv is None:
            return None, why
        a, b, moved = mv
        if moved != colour:
            return None, f'a {moved} ball moved ({a} -> {b}), not a {colour} one'
        ok, why = self.is_legal(before, colour, [a, b], goal)
        if not ok:
            return None, f'illegal move: {why}'
        return self.piece_moves(before, a, goal)[b], 'ok'
