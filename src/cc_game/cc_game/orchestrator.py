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
          ball back and makes a legal move, types a legal move, or types "force" to let the
          illegal move stand (logged as forced). Unreadable / ambiguous -> rescan, then ask the
          operator to type the move or fix the board.
  robot   greedy move -> MoveBall(a, b) -> SCAN -> compare with the expected position.
          MoveBall failure -> retry once if nothing was disturbed, else pause for the operator.
          Scan mismatch -> rescan, then pause for a human fix (or accept the scan).
until somebody wins. 'q' at any prompt = safe stop (no motion is running while prompting);
a restart resumes from a fresh scan (--resume).
Balls of colours nobody plays (2 to 4 players) are fixed obstacles taken from the start-up scan;
scan changes on them are ignored.
Every turn is logged as one JSON line (state, move, timings, scan confidence, MoveBall result).
"""

import json
import os
import time
from dataclasses import dataclass, field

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
        self.turn_log = []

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
        """
        ref = self.game.state if expected is None else expected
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
                return (self._fixed_balls(filled, ref) if fix else filled), unknown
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
        count)."""
        playing = self.playing
        out = dict(scanned)
        fixed = []
        for h in set(ref) | set(scanned):
            r, s = ref.get(h), scanned.get(h)
            if r == s:
                continue
            if (r is not None and r not in playing) or (r is None and s not in playing):
                fixed.append(h)
                if r is None:
                    out.pop(h, None)
                else:
                    out[h] = r
        if fixed and not quiet:
            self.b.say(f'scan: ignored {len(fixed)} change(s) on non-player balls '
                       f'{sorted(fixed)[:10]} (they never move)')
        return out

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
                if p.is_robot:
                    rec = self.robot_turn(p)
                else:
                    rec = self.human_turn(p)
                rec.update({'turn': g.turn, 'player': p.name, 'colour': p.colour,
                            'controller': p.controller, 'turn_time_s': time.time() - t0})
                self._log(rec)
                n += 1
            if g.winner:
                self.b.say(f'*** {g.winner.label} wins after {g.turn} moves ***')
            return g.winner
        except Stop:
            self.b.say('stopped by the operator. Restart with --resume to continue from a scan.')
            return None

    # ---- human turn ------------------------------------------------------------------------
    PROMPT_ILLEGAL = ('  -> put the ball back and make a legal move, then press Enter\n'
                      '  -> or type a legal move "from to" (the robot makes it)\n'
                      '  -> or type "force" to let this move stand anyway > ')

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

    def human_turn(self, p):
        """Wait for the human's move: made by hand (Enter -> scan) or typed "from to" (the robot
        makes it). An illegal move is reported, and the human either replaces it with a legal
        move or types "force" to let it stand."""
        g = self.game
        before = dict(g.state)
        after = None                    # the latest scan taken during this turn
        pending = None                  # illegal move awaiting "force": (path, typed)
        pending_why = ''
        ans = self._ask(f'{p.label}, {p.start} -> {p.goal}: make your move on the '
                        'board and press Enter, or type "from to" and the robot makes it > ',
                        kind='move')
        while True:
            if ans.lower() == 'force':
                if pending is None:
                    ans = self._ask('nothing to force: make your move and press Enter, or type '
                                    '"from to" > ', kind='move')
                    continue
                path, typed = pending
                self.b.say(f'forcing the illegal move {path[0]} -> {path[-1]} '
                           '(the game continues from it)')
                if typed:
                    rec = self._typed_human_move(p, before, after, path, force=True,
                                                 why=pending_why)
                    if rec is None:
                        pending, after = None, None
                        ans = self._ask('make your move and press Enter, or type "from to" > ',
                                        kind='move')
                        continue
                    return rec
                g.play(path, force=True)
                return self._human_rec(path, typed=False, by='hand', forced=True,
                                       why=pending_why)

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
                    rec = self._typed_human_move(p, before, after, path, force=False)
                    if rec is not None:
                        return rec
                    after = None
                    ans = self._ask('make your move and press Enter, or type "from to" > ',
                                    kind='move')
                    continue
                self.b.say(f'{a} -> {b} is not possible: {why}')
                ans = self._ask('type the move again as "from to", or make it on the board '
                                'and press Enter > ', kind='not_possible')
                continue

            after, unknown = self._scan(before)                     # made by hand: scan
            if after is None:
                ans = self._ask('perception is off: type your move as "from to" > ',
                                kind='move_typed')
                continue
            mv, why = g.rules.detect_move(before, after)
            if mv is None:
                pending = None
                ans = self._ask(f'could not read your move ({why}). Fix the board and press '
                                'Enter to rescan, or type the move as "from to" > ',
                                kind='unreadable')
                continue
            a, b, colour = mv
            ok, why = self._legality(p, before, a, b, colour=colour)
            if ok:
                path = g.rules.piece_moves(before, a, p.goal)[b]
                g.play(path)
                return self._human_rec(path, typed=False, by='hand')
            self.b.say(f'ILLEGAL MOVE {a} -> {b}: {why}')
            pending, pending_why = ([a, b], False), why
            ans = self._ask(self.PROMPT_ILLEGAL, kind='illegal_hand')

    def _typed_human_move(self, p, before, after, path, force, why=''):
        """Carry out a typed human move. The robot makes it, unless a scan shows the ball was
        already moved by hand. Returns the turn record, or None if the board first needs fixing.
        """
        g = self.game
        a, b = path[0], path[-1]
        if after is None:
            after, _ = self._scan(before)
        if after is None:                                           # perception off: ask
            ans = self._ask(f'{a} -> {b}: press Enter and the robot makes it, or type "h" if you '
                            'already moved it by hand > ', kind='confirm_typed')
            by_hand = ans.lower() in ('h', 'hand')
        else:
            if not diff(g.rules.apply(before, [a, b]), after):
                by_hand = True
            elif diff(before, after):
                self.b.say('the board does not match the position before your move: '
                           f'{fmt_diff(diff(before, after))}')
                self._ask('put the board back as it was and press Enter > ', kind='put_back')
                return None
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
            rec['verify'] = self._verify(dict(g.state))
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
            rec['verify'] = self._verify(dict(g.state))
        rec['state'] = g.state
        return rec

    def _verify(self, expected):
        for _ in range(2):
            scanned, unknown = self._scan(expected)
            if scanned is None:
                return 'skipped (perception off)'
            d = diff(expected, scanned)
            if not d:
                return 'ok' + (f' ({len(unknown)} unreadable)' if unknown else '')
            self.b.say(f'scan does not match the expected board: {fmt_diff(d)}')
        ans = self._ask('fix the board to match the expected position and press Enter, or type '
                        '"accept" to continue from the scanned board > ', kind='verify_fix')
        if ans.lower() == 'accept':
            self.game.state = scanned
            return f'accepted scan with {len(d)} difference(s)'
        return f'fixed by hand ({len(d)} difference(s))'
