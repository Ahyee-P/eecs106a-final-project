"""Game orchestrator (Phase 12): turns, scans, robot moves, human-move inference, fallbacks.

The state machine is pure Python; all hardware goes through a Backend:

    scan()            -> (state {hole: colour}, unknown {holes}) or None if perception is off
    move_ball(a, b)   -> MoveResult(ok, code, message, holding)
    home()            -> park the arm out of the human's way / at the scan pose
    ask(prompt)       -> str     (operator console; tests script it)
    say(text)

INIT      scan, compare the players' balls with the start layout; the operator fixes the board
          or accepts the scanned layout.
Each turn, in turn order:
  human   either moves a ball by hand and presses Enter -> SCAN -> detect the move from the
          difference, or types "from to" -> the robot makes the move (MoveBall, then a check
          scan) unless a scan shows it was already made by hand.
          Every move is checked against the rules. ILLEGAL -> say why, then the human puts the
          ball back and makes a legal move, types "undo" (the robot puts it back), types a
          legal move (the robot puts the ball back and makes it), or types "force" to let the
          illegal move stand (logged as forced).
          Other violations (cheats.KINDS) found in the scan: another player's ball moved (out
          of turn), a fixed obstacle moved, more than one ball moved, balls added or taken
          off. A change that is not a single move is confirmed by a second scan first. Then
          the human puts the board right, or "undo" (the robot moves what it can, the human
          adds / removes the rest); for an obstacle also "ignore" (a camera error).
          No change -> ask again. Scans that disagree -> ask to fix the board or type the move.
  robot   greedy move -> MoveBall(a, b) -> SCAN -> compare with the expected position.
          MoveBall failure -> retry once if nothing was disturbed, else pause for the operator.
          Scan mismatch -> rescan, then pause: a human fix, "undo" (the robot puts the board
          right) or accept the scan. Changes away from the robot's own two holes are logged as
          the board being touched during the robot's move.
until somebody wins. 'q' at any prompt = safe stop (no motion is running while prompting);
a restart resumes from a fresh scan (--resume).
Balls of colours nobody plays (2 to 4 players) are fixed obstacles taken from the start-up scan.
Single-scan changes on them are flicker and ignored (Session 2); a ball of theirs that left one
hole and appeared in another, in two scans in a row, counts as moved (detect_obstacle_moves).
Every turn is logged as one JSON line (state, move, timings, scan confidence, MoveBall result,
and 'cheats': the violations found in that turn and how each was resolved).
"""

import json
import os
import time
from dataclasses import dataclass, field

from cc_game.cheats import describe, fmt_balls, fmt_moves, match_changes, plan_restore
from cc_game.engine import Game


@dataclass
class MoveResult:
    ok: bool
    code: int = 0
    message: str = ''
    holding: bool = False
    duration_s: float = 0.0
    extra: dict = field(default_factory=dict)


# MoveBall error codes after which nothing on the board was touched: safe to retry at once
RETRY_SAFE = {5, 6, 9}          # IK_FAILED, PLAN_FAILED, GRASP_FAILED (ball still in its hole)


class Stop(Exception):
    """Operator asked to stop."""


def diff(a, b):
    """Holes whose content differs between two positions: {hole: (a, b)}."""
    return {h: (a.get(h), b.get(h)) for h in set(a) | set(b) if a.get(h) != b.get(h)}


def fmt_diff(d):
    return ', '.join(f'{h}: {x or "empty"} -> {y or "empty"}' for h, (x, y) in sorted(d.items()))


def parse_move(text):
    """'12 34' / '12-34' / '12 23 34' -> [12, 34] / [12, 23, 34]; None if not a move."""
    parts = text.replace('-', ' ').replace(',', ' ').split()
    if len(parts) < 2 or not all(p.isdigit() for p in parts):
        return None
    return [int(p) for p in parts]


class Orchestrator:
    def __init__(self, board, cfg, backend, log_path=None, position=None):
        self.cfg = cfg
        self.o = dict(cfg.get('orchestrator') or {})
        self.b = backend
        self.game = Game(board, cfg, position)
        self.log_path = log_path
        self.scan_retries = int(self.o.get('scan_retries', 2))
        self.verify = bool(self.o.get('verify_robot_moves', True))
        self.detect_obstacles = bool(self.o.get('detect_obstacle_moves', True))
        self.turn_log = []
        self.cheats = []                # violations found in the current turn (logged with it)
        self.obstacle_moves = []        # (from, to, colour) obstacle moves in the latest scan
        self.ignored_obstacle_moves = set()   # (from, to) the operator called camera errors
        self._fixed_dropped = {}
        self._obstacle_raw = {}         # {from hole of an obstacle move: what was seen there}

    # ---- helpers ---------------------------------------------------------------------------
    def _ask(self, prompt, kind='text'):
        """Ask the operator. `kind` names the question for a UI (ui.KINDS: which buttons and
        whether a move can be entered on the board map); the console ignores it."""
        ans = self.b.ask(prompt).strip()
        if ans.lower() in ('q', 'quit', 'stop'):
            raise Stop()
        return ans

    def _scan(self, expected=None, fix=True):
        """Scan, retrying while holes are unreadable. Returns (state, unknown) or (None, None).

        Unknown holes take their value from `expected` (or the current game position), so a
        single unreadable hole does not stop the game; it is logged. fix=False skips the
        non-player-ball filter (start-up scan).

        The returned state never shows a fixed obstacle changed. Obstacle balls that left one
        hole and appeared in another in this scan and in a confirming second one are put in
        self.obstacle_moves; _effective() applies them.
        """
        ref = self.game.state if expected is None else expected
        state, unknown = self._scan_filled(ref)
        self.obstacle_moves = []
        if state is None or not fix:
            return state, unknown
        out = self._fixed_balls(state, ref, quiet=True)
        moves = self._obstacle_moves(state, ref) if self.detect_obstacles else []
        moves = [m for m in moves if m[:2] not in self.ignored_obstacle_moves]
        if moves:               # one scan's flicker must not accuse anybody: confirm it
            s2, u2 = self._scan_filled(ref)
            if s2 is not None:
                state, unknown = s2, u2
                out = self._fixed_balls(s2, ref, quiet=True)
                moves = [m for m in self._obstacle_moves(s2, ref) if m in moves]
        self.obstacle_moves = moves
        self._obstacle_raw = {a: state.get(a) for a, _, _ in moves}
        moved = {h for a, b, _ in moves for h in (a, b)}
        flicker = sorted(set(self._fixed_dropped) - moved)
        if flicker:
            self.b.say(f'scan: ignored {len(flicker)} change(s) on non-player balls '
                       f'{flicker[:10]} (they never move)')
        return out, unknown

    def _effective(self, state):
        """The scanned state with the confirmed obstacle moves of the latest scan applied."""
        out = dict(state)
        for a, b, c in self.obstacle_moves:
            out[b] = c
            seen = self._obstacle_raw.get(a)            # what the camera saw on the old hole
            if seen is None:
                out.pop(a, None)
            else:
                out[a] = seen
        return out

    def _obstacle_moves(self, raw, ref):
        """Obstacle balls that left one hole (it now reads empty or another colour) and
        appeared in another (it held no ball or another colour), same colour, nearest first,
        in the unfiltered scan `raw`: [(from, to, colour)]. A lone vanish or appear is
        flicker."""
        playing = self.playing
        left = {h: r for h, r in ref.items() if r not in playing and raw.get(h) != r}
        came = {h: s for h, s in raw.items() if s not in playing and ref.get(h) != s}
        return match_changes(left, came, self.game.rules.distance).moves

    def _scan_filled(self, ref):
        """The backend scan, rescanning unreadable holes; unknown holes filled from ref."""
        prev_unknown = None
        for attempt in range(self.scan_retries + 1):
            res = self.b.scan()
            if res is None:
                return None, None
            state, unknown = res
            unknown = set(unknown)
            # the same holes unreadable again (e.g. outside the camera view): rescanning
            # cannot help, use this scan
            if not unknown or attempt == self.scan_retries or unknown == prev_unknown:
                filled = {h: c for h, c in state.items() if h not in unknown}
                for h in unknown:
                    if h in ref:
                        filled[h] = ref[h]
                return filled, unknown
            prev_unknown = unknown
            self.b.say(f'scan: {len(unknown)} unreadable hole(s) {sorted(unknown)[:10]}, '
                       'rescanning')
        return None, None

    def _fixed_balls(self, scanned, ref, quiet=False):
        """Balls of colours no player plays never move, so a scan that moves, removes or adds
        one is a perception error (Session 2: black balls flickered empty <-> black and kept
        the game rescanning). Keep the reference for those holes.

        Which colours are fixed follows the number of players: in a 2-player game the other
        four colours are, with 6 players none is (black is then a player colour and its scans
        count). The changes dropped are kept in self._fixed_dropped {hole: (ref, scanned)}."""
        playing = self.playing
        out = dict(scanned)
        fixed = []
        self._fixed_dropped = {}
        for h in set(ref) | set(scanned):
            r, s = ref.get(h), scanned.get(h)
            if r == s:
                continue
            if (r is not None and r not in playing) or (r is None and s not in playing):
                fixed.append(h)
                self._fixed_dropped[h] = (r, s)
                if r is None:
                    out.pop(h, None)
                else:
                    out[h] = r
        if fixed and not quiet:
            self.b.say(f'scan: ignored {len(fixed)} change(s) on non-player balls '
                       f'{sorted(fixed)[:10]} (they never move)')
        return out

    def _cheat(self, kinds, detail):
        """Record a violation found in this turn (cheats.KINDS); resolved later by _resolve."""
        self.cheats.append({'kinds': list(kinds), 'detail': detail})

    def _resolve(self, how):
        for c in self.cheats:
            c.setdefault('resolution', how)

    def _restore(self, target, current):
        """The robot puts the board back from `current` to `target` (cheats.plan_restore):
        it moves what it can, then asks the human to take off added balls and put back missing
        ones, and checks with a scan. Returns True once a scan matches the target."""
        rules = self.game.rules
        for _ in range(3):
            plan = plan_restore(current, target, rules.distance, rules.n)
            if plan.moves:
                self.b.say(f'robot puts the board back: {fmt_moves(plan.moves)}')
                for a, b in plan.moves:
                    self._execute(a, b)
            if plan.by_hand:
                parts = []
                if plan.extra:
                    parts.append(f'take these balls off the board: {fmt_balls(plan.extra)}')
                if plan.missing:
                    parts.append(f'put a ball back: {fmt_balls(plan.missing)}')
                if plan.blocked and not plan.extra:
                    parts.append(f'move these balls: {fmt_moves(plan.blocked)}')
                self.b.say('the robot cannot do all of it: ' + '; '.join(parts))
                self._ask('do that, then press Enter (the robot checks and finishes the rest) > ',
                          kind='restore_by_hand')
            scanned, _ = self._scan(target)
            if scanned is None:
                return True                                     # perception off: trust it
            scanned = self._effective(scanned)
            d = diff(target, scanned)
            if not d:
                self.b.say('board restored')
                return True
            self.b.say(f'the board still differs: {fmt_diff(d)}')
            current = scanned
        return False

    def _log(self, rec):
        rec['t'] = time.time()
        self.turn_log.append(rec)
        if self.log_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.log_path)), exist_ok=True)
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, default=str) + '\n')

    # ---- INIT ------------------------------------------------------------------------------
    @property
    def playing(self):
        return {p.colour for p in self.game.players}

    def _adopt_static(self, raw, ref):
        """Balls of colours nobody plays (e.g. the unused star points' balls left on the board)
        never move: take them from the start-up scan into the game position as fixed obstacles
        (the rules then see those holes as occupied: no ball lands there, balls jump over them),
        and from then on _fixed_balls ignores every scan change on them."""
        static = {h: c for h, c in raw.items() if c not in self.playing and h not in ref}
        if static:
            by = {}
            for h, c in static.items():
                by.setdefault(c, []).append(h)
            self.b.say('fixed obstacles (colours nobody plays; never moved, scan changes on them '
                       'ignored): ' + '; '.join(f'{len(v)} {c}' for c, v in sorted(by.items())))
        return static

    def init(self, resume=False):
        g = self.game
        raw, unknown = self._scan(fix=False)
        if raw is None:
            self.b.say('perception off: assuming the board matches the configured start layout')
            return
        if resume:
            g.state = dict(raw)
            self.b.say(f'resumed from a fresh scan ({len(raw)} balls)')
            return
        start = dict(g.state)
        while True:
            static = self._adopt_static(raw, start)
            ref = {**start, **static}
            scanned = self._fixed_balls(raw, ref, quiet=True)
            d = diff(ref, scanned)
            if not d:
                g.state = ref
                self.b.say('board matches the start layout')
                return
            self.b.say(f'board differs from the start layout at {len(d)} hole(s): {fmt_diff(d)}')
            ans = self._ask('fix the board and press Enter to rescan, or type "accept" to play '
                            'from the scanned layout > ', kind='init_fix')
            if ans.lower() == 'accept':
                g.state = scanned
                return
            raw, unknown = self._scan(fix=False)

    # ---- turns -----------------------------------------------------------------------------
    def run(self, resume=False, max_turns=None):
        g = self.game
        try:
            self.init(resume)
            n = 0
            while not g.over and (max_turns is None or n < max_turns):
                p = g.current
                t0 = time.time()
                self.cheats = []
                if p.is_robot:
                    rec = self.robot_turn(p)
                else:
                    rec = self.human_turn(p)
                rec.update({'turn': g.turn, 'player': p.name, 'colour': p.colour,
                            'controller': p.controller, 'turn_time_s': time.time() - t0})
                if self.cheats:
                    self._resolve('unresolved')
                    rec['cheats'] = list(self.cheats)
                self._log(rec)
                n += 1
            if g.winner:
                self.b.say(f'*** {g.winner.label} wins after {g.turn} moves ***')
            return g.winner
        except Stop:
            self.b.say('stopped by the operator. Restart with --resume to continue from a scan.')
            return None

    # ---- human turn ------------------------------------------------------------------------
    PROMPT_MOVE = 'make your move and press Enter, or type "from to" > '
    PROMPT_ILLEGAL = ('  -> put the ball back and make a legal move, then press Enter\n'
                      '  -> or type "undo": the robot puts the ball back\n'
                      '  -> or type a legal move "from to" (the robot puts the ball back and '
                      'makes it)\n'
                      '  -> or type "force" to let this move stand anyway > ')
    PROMPT_CHANGED = ('  -> put the board back as it was and make one legal move, then press '
                      'Enter\n'
                      '  -> or type "undo": the robot puts the board back\n'
                      '  -> or type a legal move "from to" (the robot puts the board back and '
                      'makes it) > ')
    PROMPT_OBSTACLE = PROMPT_CHANGED[:-2] + ('\n  -> or type "ignore" if the camera is wrong '
                                             '(the obstacle did not move) > ')

    def _legality(self, p, before, a, b, colour=None, path=None):
        """(ok, why) for player p moving the ball on a to b (or along path)."""
        colour = colour if colour is not None else before.get(a)
        if colour is not None and colour != p.colour:
            return False, (f'that is a {colour} ball; {p.label} plays {p.colour}')
        return self.game.rules.is_legal(before, p.colour, path or [a, b], p.goal)

    @staticmethod
    def _possible(before, a, b, n):
        """Can the ball on a physically go to b? (ok, why)."""
        if not (0 <= a < n and 0 <= b < n):
            return False, 'hole ids run from 0 to %d' % (n - 1)
        if a not in before:
            return False, f'hole {a} is empty'
        if b in before:
            return False, f'hole {b} is not empty'
        return True, ''

    def _scan_eff(self, expected):
        """_scan with the confirmed obstacle moves applied: (state, unknown) or (None, None)."""
        state, unknown = self._scan(expected)
        return (None, None) if state is None else (self._effective(state), unknown)

    def human_turn(self, p):
        """Wait for the human's move: made by hand (Enter -> scan) or typed "from to" (the robot
        makes it). An illegal move or another violation found in the scan is reported, and the
        human puts it right, has the robot put it right ("undo"), replaces it with a typed
        legal move, or (an illegal move only) types "force" to let it stand."""
        g = self.game
        before = dict(g.state)
        after = None                    # the latest (effective) scan taken during this turn
        pending = None                  # illegal move awaiting "force": (path, typed)
        pending_why = ''
        bad = None                      # the scanned board while it shows a violation
        ans = self._ask(f'{p.label}, {p.start} -> {p.goal}: make your move on the '
                        'board and press Enter, or type "from to" and the robot makes it > ',
                        kind='move')
        while True:
            low = ans.lower()
            if low == 'force':
                if pending is None:
                    ans = self._ask('nothing to force: ' + self.PROMPT_MOVE, kind='move')
                    continue
                path, typed = pending
                self.b.say(f'forcing the illegal move {path[0]} -> {path[-1]} '
                           '(the game continues from it)')
                if typed:
                    rec = self._typed_human_move(p, before, after, path, force=True,
                                                 why=pending_why)
                    if rec is None:
                        pending = bad = after = None
                        ans = self._ask(self.PROMPT_MOVE, kind='move')
                        continue
                    self._resolve('forced')
                    return rec
                g.play(path, force=True)
                self._resolve('forced')
                return self._human_rec(path, typed=False, by='hand', forced=True,
                                       why=pending_why)

            if low == 'undo':
                if bad is None:
                    ans = self._ask('nothing to undo: ' + self.PROMPT_MOVE, kind='move')
                    continue
                if self._restore(before, bad):
                    self._resolve('undone by the robot')
                    ans = self._ask(f'{p.label}: the board is back as before your move. '
                                    + self.PROMPT_MOVE, kind='move')
                else:
                    ans = self._ask('the robot could not put everything back. Put the board '
                                    'back as it was and ' + self.PROMPT_MOVE, kind='move')
                pending = bad = after = None
                continue

            if low == 'ignore':
                if bad is None or not self.obstacle_moves:
                    ans = self._ask('nothing to ignore: ' + self.PROMPT_MOVE, kind='move')
                    continue
                ign = [m[:2] for m in self.obstacle_moves]
                self.ignored_obstacle_moves |= set(ign)
                self.b.say(f'obstacle change(s) {fmt_moves(ign)} ignored as a camera error for '
                           'the rest of the game; rescanning')
                self._resolve('ignored (camera error)')
                pending = bad = after = None
                ans = ''                                            # rescan
                continue

            path = parse_move(ans)
            if path is not None:                                    # typed: the robot moves it
                a, b = path[0], path[-1]
                ok, why = self._possible(before, a, b, g.rules.n)
                if ok:
                    ok, why = self._legality(p, before, a, b, path=path)
                    if not ok:
                        self.b.say(f'ILLEGAL MOVE {a} -> {b}: {why}')
                        pending, pending_why = (path, True), why
                        ans = self._ask('  -> type a legal move "from to"\n'
                                        '  -> or type "force" to make this move anyway > ',
                                        kind='illegal_typed')
                        continue
                    restore = bad is not None
                    rec = self._typed_human_move(p, before, after, path, force=False,
                                                 restore=restore)
                    if rec is not None:
                        if restore:
                            self._resolve('undone by the robot (then a typed legal move)')
                        return rec
                    pending = bad = after = None
                    ans = self._ask(self.PROMPT_MOVE, kind='move')
                    continue
                self.b.say(f'{a} -> {b} is not possible: {why}')
                ans = self._ask('type the move again as "from to", or make it on the board '
                                'and press Enter > ', kind='not_possible')
                continue

            after, unknown = self._scan_eff(before)                 # made by hand: scan
            if after is None:
                ans = self._ask('perception is off: type your move as "from to" > ',
                                kind='move_typed')
                continue
            ch = match_changes(before, after, g.rules.distance)
            if ch.empty:
                pending = None
                if bad is not None:                                 # the human put it right
                    self._resolve('put back by hand')
                    bad = None
                    ans = self._ask(f'{p.label}: the board is back as before your move. '
                                    + self.PROMPT_MOVE, kind='move')
                else:
                    ans = self._ask('could not read your move (no change on the board). Fix '
                                    'the board and press Enter to rescan, or type the move as '
                                    '"from to" > ', kind='unreadable')
                continue
            if not ch.single_move:      # more than one move: confirm before accusing anybody
                again, _ = self._scan_eff(before)
                if again is None or diff(after, again):
                    pending = bad = None
                    ans = self._ask('could not read your move (two scans disagree: '
                                    f'{fmt_diff(diff(after, again or {}))}). Fix the board '
                                    'and press Enter to rescan, or type the move as "from to" '
                                    '> ', kind='unreadable')
                    continue
            kinds, lines = describe(ch, p.colour, self.playing)

            if ch.single_move:
                a, b, colour = ch.moves[0]
                ok, why = self._legality(p, before, a, b, colour=colour)
                if ok:
                    if bad is not None:
                        self._resolve('put right by hand')
                    path = g.rules.piece_moves(before, a, p.goal)[b]
                    g.play(path)
                    return self._human_rec(path, typed=False, by='hand')
                kind = kinds[0] if kinds else 'illegal_move'
                why += {'obstacle_moved': f' ({colour} balls are fixed obstacles: nobody plays '
                                          'them)',
                        'other_player_ball': ' (another player\'s ball: moved out of turn)'
                        }.get(kind, '')
                self._cheat([kind], f'{a} -> {b}: {why}')
                self.b.say(f'ILLEGAL MOVE {a} -> {b}: {why}')
                bad = after
                if kind == 'obstacle_moved':
                    pending = None
                    ans = self._ask(self.PROMPT_OBSTACLE, kind='obstacle_moved')
                else:
                    pending, pending_why = ([a, b], False), why
                    ans = self._ask(self.PROMPT_ILLEGAL, kind='illegal_hand')
                continue

            self._cheat(kinds, '; '.join(lines))
            self.b.say('ILLEGAL: the board changed by more than one legal move:\n  '
                       + '\n  '.join(lines))
            pending, bad = None, after
            if 'obstacle_moved' in kinds and self.obstacle_moves:
                ans = self._ask(self.PROMPT_OBSTACLE, kind='obstacle_moved')
            else:
                ans = self._ask(self.PROMPT_CHANGED, kind='board_changed')

    def _typed_human_move(self, p, before, after, path, force, why='', restore=False):
        """Carry out a typed human move. The robot makes it, unless a scan shows the ball was
        already moved by hand. A board that differs from the position before the move is put
        back first: by the robot at once if `restore` (the human typed this move to replace a
        violation), else the human puts it back or answers "undo". Returns the turn record,
        or None if the board first needs fixing.
        """
        g = self.game
        a, b = path[0], path[-1]
        if after is None:
            after, _ = self._scan_eff(before)
        if after is None:                                           # perception off: ask
            ans = self._ask(f'{a} -> {b}: press Enter and the robot makes it, or type "h" if you '
                            'already moved it by hand > ', kind='confirm_typed')
            by_hand = ans.lower() in ('h', 'hand')
        else:
            if not diff(g.rules.apply(before, [a, b]), after):
                by_hand = True
            elif diff(before, after):
                if not restore:
                    self.b.say('the board does not match the position before your move: '
                               f'{fmt_diff(diff(before, after))}')
                    ans = self._ask('put the board back as it was and press Enter, or type '
                                    '"undo" and the robot puts it back and makes your move > ',
                                    kind='put_back')
                    if ans.lower() != 'undo':
                        return None
                if not self._restore(before, after):
                    return None
                by_hand = False
            else:
                by_hand = False
        if by_hand:
            if hasattr(self.b, 'typed_move'):
                self.b.typed_move(path)                             # simulator: move the ball
            g.play(path, force=force)
            return self._human_rec(path, typed=True, by='hand', forced=force, why=why)
        self.b.say(f'robot makes {p.label}\'s move {a} -> {b}')
        res, attempts = self._execute(a, b)
        g.play(path, force=force)
        rec = self._human_rec(path if not force else [a, b], typed=True, by='robot',
                              forced=force, why=why)
        rec.update({'attempts': attempts, 'move_ok': res.ok, 'move_code': res.code,
                    'move_message': res.message, 'move_duration_s': res.duration_s,
                    'move_extra': res.extra})
        if self.verify:
            rec['verify'] = self._verify(dict(g.state), moved=(a, b))
        rec['state'] = g.state
        return rec

    def _human_rec(self, path, typed, by, forced=False, why=''):
        g = self.game
        if forced:
            self.b.say(f'NOTE: illegal move {path[0]} -> {path[-1]} played (forced)')
        rec = {'kind': 'human', 'move': [path[0], path[-1]], 'path': list(path),
               'manual_entry': typed, 'moved_by': by, 'forced': forced, 'state': g.state}
        if why:
            rec['illegal_reason'] = why
        return rec

    # ---- robot turn ------------------------------------------------------------------------
    def _execute(self, a, b):
        """MoveBall(a, b) with the failure handling. Returns (MoveResult, attempts)."""
        attempts, res = 0, None
        while True:
            attempts += 1
            res = self.b.move_ball(a, b)
            if res.ok:
                return res, attempts
            self.b.say(f'MoveBall {a}->{b} failed (code {res.code}): {res.message}')
            if res.holding:
                self._ask('the robot is HOLDING the ball. Take it from the gripper, put it in '
                          f'hole {b}, then press Enter > ', kind='holding')
                return MoveResult(True, res.code, 'completed by hand', False), attempts
            if res.code in RETRY_SAFE and attempts == 1:
                self.b.say('retrying once')
                continue
            ans = self._ask(f'r = retry, d = I moved the ball {a}->{b} by hand, '
                            'q = stop > ', kind='move_failed').lower()
            if ans == 'd':
                return MoveResult(True, res.code, 'completed by hand', False), attempts

    def robot_turn(self, p):
        g = self.game
        path = g.robot_move()
        if path is None:
            g.pass_turn()
            self.b.say(f'{p.label} has no legal move: pass')
            return {'kind': 'robot', 'move': None}
        a, b = path[0], path[-1]
        via = f' via {path}' if len(path) > 2 else ''
        self.b.say(f'{p.label} moves {a} -> {b}{via}')
        res, attempts = self._execute(a, b)
        g.play(path)
        rec = {'kind': 'robot', 'move': [a, b], 'path': path, 'attempts': attempts,
               'move_ok': res.ok, 'move_code': res.code, 'move_message': res.message,
               'move_duration_s': res.duration_s, 'move_extra': res.extra}
        if self.verify:
            rec['verify'] = self._verify(dict(g.state), moved=(a, b))
        rec['state'] = g.state
        return rec

    def _verify(self, expected, moved=()):
        """Scan after a robot move and compare with the expected board. On a mismatch the
        operator fixes the board, has the robot put it right ("undo"), accepts the scan, or
        (a fixed obstacle seen moved) calls it a camera error ("ignore"). Changes away from
        the robot's own holes `moved` mean the board was touched during the move (logged)."""
        restored = ''
        while True:
            for _ in range(2):
                scanned, unknown = self._scan_eff(expected)
                if scanned is None:
                    return 'skipped (perception off)'
                d = diff(expected, scanned)
                if not d:
                    return ('ok' + (f' ({len(unknown)} unreadable)' if unknown else '')
                            + restored)
                self.b.say(f'scan does not match the expected board: {fmt_diff(d)}')
            ch = match_changes(expected, scanned, self.game.rules.distance)
            kinds, lines = describe(ch, None, self.playing)
            mine = set(moved)
            touched = ([m for m in ch.moves if not mine & set(m[:2])]
                       + [x for x in ch.removed + ch.added if x[0] not in mine])
            if touched:
                self._cheat(['touched_during_robot_move'] + kinds, '; '.join(lines))
                self.b.say('ILLEGAL: the board was changed during the robot\'s move:\n  '
                           + '\n  '.join(lines))
            obstacle = bool(self.obstacle_moves)
            prompt = ('fix the board to match the expected position and press Enter, type '
                      '"undo" and the robot puts it right, or type "accept" to continue from '
                      'the scanned board')
            if obstacle:
                ans = self._ask(prompt + ', or "ignore" if the camera is wrong about the '
                                'obstacle > ', kind='verify_obstacle')
            else:
                ans = self._ask(prompt + ' > ', kind='verify_fix')
            ans = ans.lower()
            if ans == 'accept':
                self.game.state = scanned
                self._resolve('accepted (the scanned board stands)')
                return f'accepted scan with {len(d)} difference(s)'
            if ans == 'undo':
                ok = self._restore(expected, scanned)
                self._resolve('undone by the robot' if ok else 'undo incomplete')
                restored = ' (restored by the robot)'
                continue
            if ans == 'ignore' and obstacle:
                self.ignored_obstacle_moves |= {m[:2] for m in self.obstacle_moves}
                self._resolve('ignored (camera error)')
                continue
            self._resolve('fixed by hand')
            return f'fixed by hand ({len(d)} difference(s))'
