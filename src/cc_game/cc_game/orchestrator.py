"""Game orchestrator (Phase 12): turns, scans, robot moves, human-move inference, fallbacks.

The state machine is pure Python; all hardware goes through a Backend:

    scan()            -> (state {hole: colour}, unknown {holes}) or None if perception is off
    move_ball(a, b)   -> MoveResult(ok, code, message, holding)
    home()            -> park the arm out of the human's way / at the scan pose
    ask(prompt)       -> str     (operator console; tests script it)
    say(text)

INIT      scan, compare with the configured start layout; the operator fixes the board or
          accepts the scanned layout.
Each turn, in turn order:
  human   wait for Enter (or a typed move "a b" = manual fallback) -> SCAN -> infer the move
          from the difference -> check it is legal. Unreadable / illegal / ambiguous -> rescan,
          then ask the operator to type the move or fix the board.
  robot   greedy move -> MoveBall(a, b) -> SCAN -> compare with the expected position.
          MoveBall failure -> retry once if nothing was disturbed, else pause for the operator.
          Scan mismatch -> rescan, then pause for a human fix (or accept the scan).
until somebody wins. 'q' at any prompt = safe stop (no motion is running while prompting);
a restart resumes from a fresh scan (--resume).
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
    def _ask(self, prompt):
        ans = self.b.ask(prompt).strip()
        if ans.lower() in ('q', 'quit', 'stop'):
            raise Stop()
        return ans

    def _scan(self, expected=None):
        """Scan, retrying while holes are unreadable. Returns (state, unknown) or (None, None).

        Unknown holes take their value from `expected` (or the current game position), so a
        single unreadable hole does not stop the game; it is logged.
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
                return self._fixed_balls(filled, ref), unknown
            prev_unknown = unknown
            self.b.say(f'scan: {len(unknown)} unreadable hole(s) {sorted(unknown)[:10]}, '
                       'rescanning')
        return None, None

    def _fixed_balls(self, scanned, ref):
        """Balls of colours no player plays never move, so a scan that moves, removes or adds
        one is a perception error (Session 2: black balls flickered empty <-> black and kept
        the game rescanning). Keep the reference for those holes."""
        playing = {p.colour for p in self.game.players}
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
        if fixed:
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
    def init(self, resume=False):
        g = self.game
        scanned, unknown = self._scan()
        if scanned is None:
            self.b.say('perception off: assuming the board matches the configured start layout')
            return
        if resume:
            g.state = scanned
            self.b.say(f'resumed from a fresh scan ({len(scanned)} balls)')
            return
        while True:
            d = diff(g.state, scanned)
            if not d:
                self.b.say('board matches the start layout')
                return
            self.b.say(f'board differs from the start layout at {len(d)} hole(s): {fmt_diff(d)}')
            ans = self._ask('fix the board and press Enter to rescan, or type "accept" to play '
                            'from the scanned layout > ')
            if ans.lower() == 'accept':
                g.state = scanned
                return
            scanned, unknown = self._scan()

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
                self.b.say(f'*** {g.winner.name} ({g.winner.colour}) wins after {g.turn} moves ***')
            return g.winner
        except Stop:
            self.b.say('stopped by the operator. Restart with --resume to continue from a scan.')
            return None

    def human_turn(self, p):
        g = self.game
        before = dict(g.state)
        manual = False
        ans = self._ask(f'{p.name} ({p.colour}): make your move, then press Enter '
                        '(or type it as "from to") > ')
        while True:
            path = parse_move(ans)
            if path is not None:
                manual = True
                ok, why = g.rules.is_legal(before, p.colour, path, p.goal)
                if ok:
                    break
                ans = self._ask(f'not legal: {why}. Type the move again > ')
                continue
            after, unknown = self._scan(before)
            if after is None:
                ans = self._ask('perception is off: type your move as "from to" > ')
                continue
            path, why = g.rules.infer_move(before, after, p.colour, p.goal)
            if path is not None:
                break
            ans = self._ask(f'could not read your move ({why}). Fix the board and press Enter '
                            'to rescan, or type the move as "from to" > ')
        if manual and hasattr(self.b, 'typed_move'):
            self.b.typed_move(path)
        g.play(path)
        return {'kind': 'human', 'move': [path[0], path[-1]], 'path': path,
                'manual_entry': manual, 'state': g.state}

    def robot_turn(self, p):
        g = self.game
        path = g.robot_move()
        if path is None:
            g.pass_turn()
            self.b.say(f'{p.name} has no legal move: pass')
            return {'kind': 'robot', 'move': None}
        a, b = path[0], path[-1]
        via = f' via {path}' if len(path) > 2 else ''
        self.b.say(f'{p.name} ({p.colour}) moves {a} -> {b}{via}')
        attempts, res = 0, None
        while True:
            attempts += 1
            res = self.b.move_ball(a, b)
            if res.ok:
                break
            self.b.say(f'MoveBall {a}->{b} failed (code {res.code}): {res.message}')
            if res.holding:
                self._ask('the robot is HOLDING the ball. Take it from the gripper, put it in '
                          f'hole {b}, then press Enter > ')
                res = MoveResult(True, res.code, 'completed by hand', False)
                break
            if res.code in RETRY_SAFE and attempts == 1:
                self.b.say('retrying once')
                continue
            ans = self._ask(f'r = retry, d = I moved the ball {a}->{b} by hand, '
                            'q = stop > ').lower()
            if ans == 'd':
                res = MoveResult(True, res.code, 'completed by hand', False)
                break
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
                        '"accept" to continue from the scanned board > ')
        if ans.lower() == 'accept':
            self.game.state = scanned
            return f'accepted scan with {len(d)} difference(s)'
        return f'fixed by hand ({len(d)} difference(s))'
