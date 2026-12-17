"""Board changes: what happened between two positions, and how the robot puts it back (pure Python).

match_changes(before, after, distance)
    explains the difference as ball moves (a ball of one colour left a hole and a ball of the
    same colour appeared in another; paired nearest first), balls added and balls removed.
describe(changes, mover, playing)
    words it for the operator and names the kinds of violation (KINDS).
plan_restore(current, target, distance, n)
    the robot's undo: hole-to-hole moves that turn `current` back into `target`, ordered so
    every move lands in an empty hole (a ball blocking a cycle is first parked in a free hole),
    and what is left for the human: balls to take off the board, balls to put back.

Positions are dicts {hole: colour} of the occupied holes, as everywhere in cc_game.
"""

from dataclasses import dataclass, field

# kinds of violation, as logged in the turn record ('cheats': [{kind, detail, resolution}])
KINDS = {
    'illegal_move': 'an illegal move of the player\'s own ball',
    'other_player_ball': 'another player\'s ball was moved (out of turn)',
    'obstacle_moved': 'a fixed obstacle (a colour nobody plays) was moved',
    'multiple_moves': 'more than one ball was moved',
    'ball_added': 'a ball was put on the board',
    'ball_removed': 'a ball was taken off the board',
    'touched_during_robot_move': 'the board was changed while the robot was moving',
}


@dataclass
class Changes:
    moves: list = field(default_factory=list)      # (from, to, colour)
    removed: list = field(default_factory=list)    # (hole, colour): left, not seen elsewhere
    added: list = field(default_factory=list)      # (hole, colour): appeared from nowhere

    @property
    def empty(self):
        return not (self.moves or self.removed or self.added)

    @property
    def single_move(self):
        return len(self.moves) == 1 and not self.removed and not self.added

    def holes(self):
        out = set()
        for a, b, _ in self.moves:
            out |= {a, b}
        out |= {h for h, _ in self.removed} | {h for h, _ in self.added}
        return out


def match_changes(before, after, distance):
    """Explain after vs before as moves (same colour, nearest pairs first), removals, additions.

    A hole whose colour changed counts as one ball leaving it and another arriving."""
    left, appeared = {}, {}
    for h in set(before) | set(after):
        b, a = before.get(h), after.get(h)
        if b == a:
            continue
        if b is not None:
            left.setdefault(b, []).append(h)
        if a is not None:
            appeared.setdefault(a, []).append(h)
    ch = Changes()
    for c in sorted(set(left) | set(appeared)):
        srcs, dsts = sorted(left.get(c, [])), sorted(appeared.get(c, []))
        used_s, used_d = set(), set()
        for _, s, d in sorted((distance(s, d), s, d) for s in srcs for d in dsts):
            if s in used_s or d in used_d:
                continue
            used_s.add(s)
            used_d.add(d)
            ch.moves.append((s, d, c))
        ch.removed += [(s, c) for s in srcs if s not in used_s]
        ch.added += [(d, c) for d in dsts if d not in used_d]
    ch.moves.sort()
    ch.removed.sort()
    ch.added.sort()
    return ch


def describe(ch, mover=None, playing=()):
    """(kinds, lines): the violations in a change and one line per ball, for the operator.

    mover: the colour whose turn it is (None: nobody may touch the board, e.g. the robot's
    turn); playing: the colours in the game (others are fixed obstacles)."""
    kinds, lines = [], []

    def add(k):
        if k not in kinds:
            kinds.append(k)

    for a, b, c in ch.moves:
        note = ''
        if c not in playing:
            add('obstacle_moved')
            note = f' (a fixed obstacle: nobody plays {c})'
        elif mover is not None and c != mover:
            add('other_player_ball')
            note = f' ({c} is another player\'s colour: moved out of turn)'
        lines.append(f'{c} ball moved {a} -> {b}{note}')
    if len(ch.moves) > 1:
        add('multiple_moves')
    swapped = {h for h, _ in ch.removed} & {h for h, _ in ch.added}
    for h, c in ch.removed:
        if h not in swapped:
            add('ball_removed')
            lines.append(f'{c} ball taken off the board from hole {h}')
    for h, c in ch.added:
        if h in swapped:
            was = next(x for y, x in ch.removed if y == h)
            add('ball_removed')
            add('ball_added')
            lines.append(f'hole {h}: {was} ball replaced by a {c} ball (balls swapped, or a '
                         'misread)')
        else:
            add('ball_added')
            lines.append(f'{c} ball added in hole {h}')
    return kinds, lines


@dataclass
class RestorePlan:
    moves: list = field(default_factory=list)      # (from, to) in execution order
    extra: list = field(default_factory=list)      # (hole, colour) the human takes off
    missing: list = field(default_factory=list)    # (hole, colour) the human puts back
    blocked: list = field(default_factory=list)    # (from, to) the robot could not order

    @property
    def by_hand(self):
        return bool(self.extra or self.missing or self.blocked)


def plan_restore(current, target, distance, n):
    """Robot moves that turn `current` into `target` (see the module docstring).

    Balls in `current` but not in `target` (added) and balls missing from `current` cannot be
    fixed by a hole-to-hole move: they are left to the human, and a move whose destination
    holds such a ball waits for them (`blocked`)."""
    ch = match_changes(target, current, distance)
    todo = [(d, s) for s, d, _ in ch.moves]           # the ball now on d goes back to s
    occ = set(current)
    target_holes = set(target)
    plan = RestorePlan(extra=list(ch.added), missing=list(ch.removed))
    while todo:
        ready = [m for m in todo if m[1] not in occ]
        if ready:
            m = min(ready, key=lambda m: (distance(*m), m))
            todo.remove(m)
            occ.discard(m[0])
            occ.add(m[1])
            plan.moves.append(m)
            continue
        # every destination left is occupied: by a ball that must move itself (a cycle, e.g.
        # two balls swapped) or by an added ball (the human removes it first)
        sources = {m[0] for m in todo}
        cyc = [m for m in todo if m[1] in sources]
        dests = {m[1] for m in todo}
        free = [h for h in range(n) if h not in occ and h not in target_holes and h not in dests]
        if not cyc or not free:
            plan.blocked = sorted(todo)
            break
        blocker = min(cyc)[1]
        park = min(free, key=lambda h: (distance(blocker, h), h))
        plan.moves.append((blocker, park))
        occ.discard(blocker)
        occ.add(park)
        todo = [(park, m[1]) if m[0] == blocker else m for m in todo]
    return plan


def fmt_moves(moves):
    return ', '.join(f'{a} -> {b}' for a, b in moves)


def fmt_balls(balls):
    return ', '.join(f'{c} on {h}' for h, c in balls)
