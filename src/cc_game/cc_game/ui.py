"""Browser UI for the game: `ros2 run cc_game play --ui` (with the robot) or `play --sim --ui`.

A small web server (Python standard library only, nothing to install) serves one page,
cc_game/web/index.html, at http://localhost:8080. The page sets up the game (number of players,
human-controlled colours, "go"), shows a live colour map of the board, takes the human's moves
(click a ball, then a hole: the robot makes the move; or move it by hand and press Scan) and
answers every operator question with buttons. Stop = the console's "q": it takes effect at the
next question or turn, never during a running MoveBall (the pendant / `cc stop` stay the
emergency stop).

Pieces:
  Hub             the state the page shows (thread-safe), the pending question and its answer
  UiBackend       wraps SimBackend / RosBackend: questions go to the page, scans / MoveBall /
                  messages are recorded for the map, the progress bar and the log
  UiOrchestrator  the console orchestrator, publishing the board after every step and
                  honouring Stop
  make_server     the HTTP server: GET / (page), GET /api/board, GET /api/state?v=N (waits up
                  to 20 s for a change), POST /api/start | answer | stop | hint
  serve           the loop: wait for the page's set-up, play, report, repeat
The game logic is unchanged: the questions are the console's, labelled with a kind (KINDS).
"""

import json
import math
import os
import queue
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from cc_game import greedy
from cc_game.orchestrator import Orchestrator, Stop, diff
from cc_game.players import (PLAYER_COUNTS, ConfigError, load_players, multiplayer_cfg,
                             seat_colours, seat_triangles)

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web')

_SCAN = ('I moved a ball: scan', '', 'primary')
_FORCE = ('Force this move', 'force', 'danger')
_UNDO = ('Robot puts it back', 'undo', '')
_FIXED = ('I fixed it: scan again', '', 'primary')
_IGNORE = ('Camera is wrong: ignore', 'ignore', '')
# Every question the orchestrator asks (Orchestrator._ask kind=...): title, what to do, whether
# a move can be entered on the map, and the buttons (label, answer sent, style).
KINDS = {
    'move': dict(
        title='Your move',
        text='Move a ball on the board, then press Scan. Or click one of your balls and then a '
             'hole on the map: the robot makes that move.',
        map=True, buttons=[_SCAN]),
    'move_typed': dict(
        title='Your move',
        text='Perception is off: click one of your balls and then a hole on the map.',
        map=True, buttons=[]),
    'not_possible': dict(
        title='Not possible',
        text='That move cannot be made (see above). Enter another on the map, or make it on the '
             'board and press Scan.',
        map=True, buttons=[_SCAN]),
    'unreadable': dict(
        title='Could not read your move',
        text='The camera could not work out the move (see above). Fix the board and rescan, or '
             'enter the move on the map.',
        map=True, buttons=[('Rescan', '', 'primary')]),
    'illegal_typed': dict(
        title='Illegal move',
        text='That move breaks the rules (see above). Enter a legal move on the map, or force '
             'this one (it is logged as forced).',
        map=True, buttons=[_FORCE]),
    'illegal_hand': dict(
        title='Illegal move',
        text='That move breaks the rules (see above). Put the ball back, make a legal move and '
             'scan again; or let the robot put the ball back; or enter a legal move on the map '
             '(the robot puts the ball back and makes it); or force this one (it is logged as '
             'forced).',
        map=True, buttons=[_FIXED, _UNDO, _FORCE]),
    'board_changed': dict(
        title='Board changed',
        text='The board changed by more than one legal move (see above). Put it back and make '
             'one legal move, then scan; or let the robot put it back; or enter a legal move '
             'on the map (the robot puts the board back and makes it).',
        map=True, buttons=[_FIXED, _UNDO]),
    'obstacle_moved': dict(
        title='Fixed obstacle moved',
        text='A ball of a colour nobody plays moved (see above). Put it back and scan, let the '
             'robot put it back, or enter a legal move on the map. If the camera is wrong and '
             'nothing moved, ignore it.',
        map=True, buttons=[_FIXED, _UNDO, _IGNORE]),
    'restore_by_hand': dict(
        title='The robot needs a hand',
        text='The robot cannot add or remove balls (see above). Do that, then continue: the '
             'robot checks the board and finishes the rest.',
        map=False, buttons=[('Done', '', 'primary')]),
    'confirm_typed': dict(
        title='Who moves the ball?',
        text='Perception is off. Should the robot make this move, or did you already make it?',
        map=False, buttons=[('Robot makes the move', '', 'primary'),
                            ('I already moved it by hand', 'h', '')]),
    'put_back': dict(
        title='Board changed',
        text='The board does not match the position before your move (see above). Put it back '
             'as it was, or let the robot put it back and then make your move.',
        map=False, buttons=[('Done: the board is back', '', 'primary'),
                            ('Robot puts it back and moves', 'undo', '')]),
    'init_fix': dict(
        title='Board differs from the start layout',
        text='Outlined holes differ (see above). Fix the board and rescan, or play from the '
             'layout the camera sees.',
        map=False, buttons=[('Rescan', '', 'primary'),
                            ('Play from the scanned layout', 'accept', '')]),
    'verify_fix': dict(
        title='Board does not match',
        text='After the move the camera does not see the expected board (outlined holes). Fix '
             'the board to match the map, let the robot put it right, or continue from what '
             'the camera sees.',
        map=False, buttons=[('Board fixed: continue', '', 'primary'), _UNDO,
                            ('Accept the scan', 'accept', '')]),
    'verify_obstacle': dict(
        title='Board does not match',
        text='After the move the camera does not see the expected board (outlined holes), and '
             'a fixed obstacle seems to have moved. Fix the board, let the robot put it right, '
             'accept the scan, or ignore the obstacle if the camera is wrong.',
        map=False, buttons=[('Board fixed: continue', '', 'primary'), _UNDO,
                            ('Accept the scan', 'accept', ''), _IGNORE]),
    'holding': dict(
        title='Robot is holding the ball',
        text='Take the ball from the gripper and put it in the target hole (arrow on the map).',
        map=False, buttons=[('Done: ball placed', '', 'primary')]),
    'move_failed': dict(
        title='Robot move failed',
        text='The robot could not finish the move (see above).',
        map=False, buttons=[('Retry', 'r', 'primary'), ('I moved the ball by hand', 'd', ''),
                            ('Stop the game', 'q', 'danger')]),
    'text': dict(title='Question', text='', map=False, buttons=[('Continue', '', 'primary')]),
}

SIDE = {'tri_150': 'near the robot', 'tri_210': 'near the robot', 'tri_330': 'far side',
        'tri_030': 'far side', 'tri_090': 'left side', 'tri_270': 'right side'}
MAX_LOG = 400


def board_payload(board, base_cfg, start_colours):
    """Static data for the page: hole positions (mm), triangles, outline, set-up options."""
    first = base_cfg.get('first_triangle', 'tri_150')
    xy = board.xy * 1000.0
    near = [t for t, s in SIDE.items() if s == 'near the robot' and t in board.triangles]
    cx = sum(xy[board.triangles[t]].mean(axis=0)[0] for t in near)
    cy = sum(xy[board.triangles[t]].mean(axis=0)[1] for t in near)
    options = {}
    for n in PLAYER_COUNTS:
        tris = seat_triangles(n, first)
        options[str(n)] = [{'colour': c, 'triangle': t, 'side': SIDE.get(t, 'side')}
                           for t, c in zip(tris, seat_colours(tris, start_colours))]
    return {
        'holes': [[h, round(float(x), 2), round(float(y), 2)] for h, (x, y) in enumerate(xy)],
        'pitch_mm': board.pitch * 1000.0,
        'triangles': board.triangles,
        'outline': [[round(float(x) * 1000.0, 2), round(float(y) * 1000.0, 2)]
                    for x, y in board.outline],
        'robot_angle_deg': math.degrees(math.atan2(cy, cx)) if near else 180.0,
        'start_colours': start_colours or {},
        'counts': list(PLAYER_COUNTS),
        'options': options,
    }


def game_snapshot(orch, scan=None):
    """What the map and the side panel show, from the orchestrator's game (main thread)."""
    g = orch.game
    board = g.board
    cur = None if g.over else g.current
    players = []
    for p in g.players:
        players.append({'name': p.name, 'label': p.label, 'colour': p.colour,
                        'controller': p.controller, 'start': p.start, 'goal': p.goal,
                        'home': sum(1 for h in board.triangles[p.goal]
                                    if g.state.get(h) == p.colour)})
    legal = {}
    if cur is not None and not cur.is_robot:
        for a, c in g.state.items():
            if c == cur.colour:
                moves = g.rules.piece_moves(g.state, a, cur.goal)
                if moves:
                    legal[str(a)] = {str(b): list(path) for b, path in moves.items()}
    last = None
    for name, path in reversed(g.history):
        if path:
            last = {'player': name, 'path': list(path)}
            break
    flags = {'unknown': [], 'disagree': {}}
    if scan is not None:
        seen, unknown = scan
        playing = {p.colour for p in g.players}
        flags['unknown'] = sorted(unknown)
        for h, (want, got) in diff(g.state, seen).items():
            if h not in unknown and (want in playing or got in playing):
                flags['disagree'][str(h)] = [want, got]
    return {'turn': g.turn, 'current': cur.name if cur else None,
            'current_human': bool(cur is not None and not cur.is_robot),
            'players': players, 'position': {str(h): c for h, c in g.state.items()},
            'last': last, 'legal': legal, 'forced': list(g.forced),
            'winner': g.winner.label if g.winner else None, 'over': g.over,
            'max_turns': g.max_turns, 'scan': flags}


class Hub:
    """Everything the page shows, guarded by one condition variable. The game thread writes,
    HTTP threads read (and post answers). `version` changes on every update."""

    def __init__(self, board, base_cfg, start_colours=None, fixed_cfg=None, mode='robot',
                 perception=True):
        self.board = board
        self.base_cfg = dict(base_cfg)
        self.start_colours = start_colours
        self.fixed_cfg = fixed_cfg
        self.board_json = board_payload(board, base_cfg, start_colours)
        self.board_json['fixed_players'] = (fixed_cfg or {}).get('players') if fixed_cfg else None
        self.board_json['mode'] = mode                      # 'sim': no physical board
        self.board_json['perception'] = bool(perception)
        self.cond = threading.Condition()
        self.version = 0
        self.phase = 'setup'           # setup, starting, playing, over, stopped, error
        self.message = ''
        self.log = []
        self._seq = 0
        self._log_from = 0
        self.prompt = None
        self._pid = 0
        self.answers = queue.Queue()
        self.stop_requested = False
        self.game = None
        self.scan = None               # latest raw scan: (state, unknown)
        self.robot = None              # MoveBall in progress: from, to, stage, attempt
        self.activity = None
        self.hint = None
        self.cfg = None                # the running (or last) game's config
        self.rules = None
        self.log_path = None
        self._start = queue.Queue()

    # ---- internal ---------------------------------------------------------------------------
    def _bump(self):
        self.version += 1
        self.cond.notify_all()

    def _add_log(self, text, level=''):
        self._seq += 1
        self.log.append({'seq': self._seq, 't': time.time(), 'text': str(text), 'level': level})
        del self.log[:-MAX_LOG]

    # ---- read (HTTP threads) ----------------------------------------------------------------
    def snapshot(self):
        with self.cond:
            return {'version': self.version, 'phase': self.phase, 'message': self.message,
                    'game': self.game, 'prompt': self.prompt, 'robot': self.robot,
                    'activity': self.activity, 'hint': self.hint, 'log': list(self.log),
                    'stop_requested': self.stop_requested, 'log_path': self.log_path,
                    'can_resume': self.cfg is not None and self.phase in ('stopped', 'error'),
                    'players_cfg': (self.cfg or {}).get('players')}

    def wait(self, version, timeout=20.0):
        with self.cond:
            self.cond.wait_for(lambda: self.version != version, timeout)
        return self.snapshot()

    # ---- requests from the page -------------------------------------------------------------
    def request_start(self, body):
        """Validate the page's set-up and hand it to the game loop. Returns '' or an error."""
        with self.cond:
            if self.phase not in ('setup', 'over', 'stopped', 'error'):
                return 'a game is already running'
            action = body.get('action', 'new')
            try:
                if action == 'resume':
                    if self.cfg is None:
                        return 'no game to resume'
                    cfg = self.cfg
                elif action == 'fixed':
                    if not self.fixed_cfg:
                        return 'no player list was given with --config'
                    cfg = self.fixed_cfg
                else:
                    n = int(body.get('players'))
                    humans = [str(c).lower() for c in body.get('humans') or []]
                    cfg = multiplayer_cfg(self.base_cfg, n, start_colours=self.start_colours,
                                          human_colours=humans)
                load_players(cfg, self.board)
            except (ConfigError, ValueError, TypeError) as e:
                return str(e)
            self.phase = 'starting'
            self.message = ''
            self._bump()
        self._start.put({'action': action, 'cfg': cfg})
        return ''

    def answer(self, prompt_id, text):
        with self.cond:
            if self.prompt is None or self.prompt['id'] != prompt_id:
                return False                    # already answered (double click, other tab)
            label = next((b['label'] for b in self.prompt['buttons'] if b['answer'] == text),
                         None)
            self.prompt = None
            self._add_log(f'operator: {label or text or "continue"}', 'answer')
            self._log_from = self._seq + 1
            self._bump()
        self.answers.put(text)
        return True

    def request_stop(self):
        with self.cond:
            if self.phase not in ('playing', 'starting'):
                return False
            if not self.stop_requested:
                self.stop_requested = True
                self._add_log('stop requested: the game stops at the next question or turn '
                              '(a running robot move finishes first)', 'warn')
            if self.prompt is not None:
                self.prompt = None
                self.answers.put('q')
            self._bump()
        return True

    def request_hint(self):
        with self.cond:
            g, rules = self.game, self.rules
            if not g or not g.get('current_human') or rules is None:
                return 'hints are given on a human turn'
            p = next(p for p in g['players'] if p['name'] == g['current'])
            state = {int(h): c for h, c in g['position'].items()}
            turn = g['turn']
        ranked = greedy.score_moves(rules, state, p['colour'], p['goal'])
        if not ranked:
            return 'no legal move'
        text = greedy.explain(rules, state, p['colour'], p['goal'], top=3)
        with self.cond:
            self.hint = {'turn': turn, 'path': list(ranked[0][1])}
            self._add_log('hint (best first):\n' + text, 'hint')
            self._bump()
        return ''

    # ---- from the game thread ---------------------------------------------------------------
    def wait_for_start(self, timeout=None):
        return self._start.get(timeout=timeout)

    def begin(self, cfg, log_path):
        with self.cond:
            self.cfg, self.log_path = cfg, log_path
            self.stop_requested = False
            self.game = self.scan = self.robot = self.activity = self.hint = self.prompt = None
            self.rules = None
            while not self.answers.empty():
                self.answers.get_nowait()
            self.phase, self.message = 'playing', ''
            who = ', '.join(f'{p["colour"]} ({p.get("controller", "robot")})'
                            for p in cfg.get('players') or [])
            self._add_log(f'--- new game: {who}', 'title')
            self._log_from = self._seq + 1
            self._bump()

    def finish(self, phase, message):
        with self.cond:
            self.phase, self.message = phase, message
            self.prompt = self.robot = self.activity = None
            self._add_log(message, 'title' if phase == 'over' else 'warn')
            self._bump()

    def ask(self, prompt, kind):
        spec = KINDS.get(kind, KINDS['text'])
        with self.cond:
            if self.stop_requested:
                return 'q'
            while not self.answers.empty():
                self.answers.get_nowait()
            self._pid += 1
            self.prompt = {'id': self._pid, 'kind': kind, 'title': spec['title'],
                           'text': spec['text'], 'raw': prompt.strip(), 'map': spec['map'],
                           'buttons': [{'label': lb, 'answer': a, 'style': s}
                                       for lb, a, s in spec['buttons']],
                           'log_from': self._log_from}
            self._bump()
        return self.answers.get()

    def say(self, text):
        with self.cond:
            low = str(text).lower()
            level = ('warn' if any(w in low for w in ('illegal', 'failed', 'not possible',
                                                      'does not match', 'differs', 'could not',
                                                      'unreadable', 'timed out'))
                     else '')
            self._add_log(text, level)
            self._bump()

    def set_game(self, snap, rules):
        with self.cond:
            self.game, self.rules = snap, rules
            self._bump()

    def set_scan(self, res):
        with self.cond:
            self.scan = None if res is None else (dict(res[0]), set(res[1]))

    def get_scan(self):
        with self.cond:
            return self.scan

    def set_robot(self, robot):
        with self.cond:
            self.robot = robot
            if robot is not None and self.game is not None:
                self.scan = None                # the board is changing: old flags are stale
                self.game = dict(self.game, scan={'unknown': [], 'disagree': {}})
            self._bump()

    def set_stage(self, stage, attempt):
        with self.cond:
            if self.robot is not None:
                self.robot = dict(self.robot, stage=stage, attempt=attempt)
                self._bump()

    def set_activity(self, text):
        with self.cond:
            self.activity = text
            self._bump()


class UiBackend:
    """Wraps the real backend (SimBackend or RosBackend): the hardware calls go through
    unchanged, questions go to the page, and every step is recorded for it."""

    def __init__(self, inner, hub, move_delay=0.0):
        self.inner = inner
        self.hub = hub
        self.move_delay = move_delay    # simulator: seconds per robot move, to watch the map
        if hasattr(inner, 'on_stage'):
            inner.on_stage = hub.set_stage

    def __getattr__(self, name):        # home(), typed_move() (simulator) ...
        return getattr(self.inner, name)

    def say(self, text):
        self.inner.say(text)
        if str(text).startswith('stopped by the operator. Restart with --resume'):
            return                      # the page offers "Resume this game" instead
        self.hub.say(text)

    def ask(self, prompt, kind='text'):
        print(f'[waiting for the browser] {prompt.strip()}', flush=True)
        return self.hub.ask(prompt, kind)

    def scan(self):
        self.hub.set_activity('scanning the board')
        try:
            res = self.inner.scan()
        finally:
            self.hub.set_activity(None)
        self.hub.set_scan(res)
        return res

    def move_ball(self, a, b):
        self.hub.set_robot({'from': a, 'to': b, 'stage': 'starting', 'attempt': 1})
        try:
            if self.move_delay:
                time.sleep(self.move_delay)
            return self.inner.move_ball(a, b)
        finally:
            self.hub.set_robot(None)


class UiOrchestrator(Orchestrator):
    """The console orchestrator, publishing the board after every step for the page."""

    def __init__(self, board, cfg, backend, hub, **kw):
        super().__init__(board, cfg, backend, **kw)
        self.hub = hub

    def _publish(self):
        self.hub.set_game(game_snapshot(self, self.hub.get_scan()), self.game.rules)

    def _check_stop(self):
        if self.hub.stop_requested:
            raise Stop()

    def _ask(self, prompt, kind='text'):
        self._check_stop()
        self._publish()
        ans = self.b.ask(prompt, kind).strip()
        if ans.lower() in ('q', 'quit', 'stop'):
            raise Stop()
        return ans

    def _scan(self, expected=None, fix=True):
        out = super()._scan(expected, fix)
        self._publish()
        return out

    def _log(self, rec):
        super()._log(rec)
        self._publish()

    def robot_turn(self, p):
        self._check_stop()
        self._publish()
        return super().robot_turn(p)

    def human_turn(self, p):
        self._check_stop()
        self._publish()
        return super().human_turn(p)


class _Handler(BaseHTTPRequestHandler):
    hub = None                          # set by make_server
    server_version = 'cc_game_ui'

    def log_message(self, fmt, *args):  # quiet: the terminal shows the game log
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj).encode('utf-8'), 'application/json')

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ('/', '/index.html'):
            with open(os.path.join(WEB_DIR, 'index.html'), 'rb') as f:
                self._send(200, f.read(), 'text/html; charset=utf-8')
        elif u.path == '/api/board':
            self._json(self.hub.board_json)
        elif u.path == '/api/state':
            try:
                v = int(parse_qs(u.query).get('v', ['-1'])[0])
            except ValueError:
                v = -1
            self._json(self.hub.wait(v) if v >= 0 else self.hub.snapshot())
        else:
            self._json({'error': 'not found'}, 404)

    def _same_origin(self):
        """Refuse requests another web site makes from the operator's browser: they cannot
        send JSON without a preflight (which this server does not answer), and a browser
        always names their origin."""
        if 'application/json' not in self.headers.get('Content-Type', ''):
            return False
        origin = self.headers.get('Origin')
        return origin is None or urlparse(origin).netloc == self.headers.get('Host')

    def do_POST(self):
        if not self._same_origin():
            self._json({'error': 'forbidden'}, 403)
            return
        try:
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            self._json({'error': 'bad JSON'}, 400)
            return
        hub, path = self.hub, urlparse(self.path).path
        if path == '/api/start':
            err = hub.request_start(body)
            self._json({'ok': not err, 'error': err}, 200 if not err else 409)
        elif path == '/api/answer':
            ok = hub.answer(body.get('id'), str(body.get('text', '')))
            self._json({'ok': ok}, 200 if ok else 409)
        elif path == '/api/stop':
            self._json({'ok': hub.request_stop()})
        elif path == '/api/hint':
            err = hub.request_hint()
            self._json({'ok': not err, 'error': err}, 200 if not err else 409)
        else:
            self._json({'error': 'not found'}, 404)


def make_server(hub, host='127.0.0.1', port=8080):
    handler = type('Handler', (_Handler,), {'hub': hub})
    srv = ThreadingHTTPServer((host, port), handler)
    srv.daemon_threads = True
    return srv


def serve(board, base_cfg, make_backend, new_log_path, host='127.0.0.1', port=8080,
          start_colours=None, fixed_cfg=None, resume_first=False, move_delay=0.0,
          max_games=None, server_ready=None, mode='robot', perception=True):
    """Run the UI: serve the page, then play every game the page starts, until Ctrl-C.

    make_backend(cfg, resume) -> SimBackend / RosBackend for that game (may reuse one);
    new_log_path() -> turn-log path of a new game. resume_first: the first game the page
    starts continues from a fresh scan (--resume). server_ready(srv): called once the server
    listens (tests read the port from it). mode: 'sim' or 'robot' (the page adapts its
    wording; in 'sim' there is no physical board, so moves are entered on the map).
    """
    hub = Hub(board, base_cfg, start_colours, fixed_cfg, mode=mode, perception=perception)
    srv = make_server(hub, host, port)
    threading.Thread(target=srv.serve_forever, name='cc_game_ui', daemon=True).start()
    shown = 'localhost' if host in ('127.0.0.1', '0.0.0.0', '') else host
    print(f'\ngame UI: open http://{shown}:{srv.server_address[1]} in a browser '
          '(Ctrl-C here to quit)\n', flush=True)
    if server_ready is not None:
        server_ready(srv, hub)
    games = 0
    try:
        while max_games is None or games < max_games:
            req = hub.wait_for_start()
            resume = req['action'] == 'resume' or (resume_first and games == 0)
            games += 1
            cfg = req['cfg']
            log = new_log_path()
            hub.begin(cfg, log)
            try:
                backend = make_backend(cfg, resume)
            except Exception as e:      # e.g. move_ball / board_scan not running
                traceback.print_exc()
                hub.finish('error', f'could not start the game: {e}')
                continue
            orch = UiOrchestrator(board, cfg, UiBackend(backend, hub, move_delay), hub,
                                  log_path=log)
            try:
                winner = orch.run(resume=resume)
            except Exception as e:
                traceback.print_exc()
                hub.finish('error', f'the game stopped with an error: {e}. Resume continues '
                                    'from a fresh scan.')
                continue
            orch._publish()
            g = orch.game
            if winner is not None:
                hub.finish('over', f'{winner.label} wins after {g.turn} moves')
            elif g.over:
                hub.finish('over', f'no winner after {g.turn} moves (max_turns)')
            else:
                hub.finish('stopped', f'stopped by the operator after {g.turn} moves. Resume '
                                      'continues from a fresh scan of the board.')
    except KeyboardInterrupt:
        print('\nUI stopped', flush=True)
    finally:
        srv.shutdown()
        srv.server_close()
    return hub
