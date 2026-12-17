"""play --ui: the hub, the HTTP API and whole simulated games driven through it (no browser)."""

import http.client
import inspect
import json
import re
import threading
import time

import pytest

from cc_game import orchestrator, ui
from cc_game.backends import SimBackend
from cc_game.players import load_players, start_position

BASE = {'first_triangle': 'tri_150', 'rules': {'pieces_stay_in_goal': True, 'max_turns': 600},
        'orchestrator': {'scan_retries': 1}}


def test_every_question_has_a_kind():
    """Each operator question in the orchestrator names a kind the page knows."""
    src = inspect.getsource(orchestrator.Orchestrator)
    kinds = re.findall(r"kind='(\w+)'\)(?!:)", src)        # calls, not the def's default
    assert len(kinds) >= 14
    assert set(kinds) <= set(ui.KINDS)
    assert src.count('self._ask(') == len(kinds)


def test_board_payload(board):
    b = ui.board_payload(board, BASE, None)
    assert len(b['holes']) == 121
    assert abs(abs(b['robot_angle_deg']) - 180.0) < 1e-6     # tri_150 / tri_210 side
    assert [o['colour'] for o in b['options']['2']] == ['blue', 'red']
    assert len(b['options']['6']) == 6
    json.dumps(b)


def test_request_start_validates(board):
    hub = ui.Hub(board, BASE)
    assert 'not in a 2-player game' in hub.request_start({'players': 2, 'humans': ['green']})
    assert hub.request_start({'players': 5, 'humans': []})
    assert hub.request_start({'action': 'resume'}) == 'no game to resume'
    assert hub.request_start({'players': 3, 'humans': ['yellow']}) == ''
    req = hub.wait_for_start(timeout=1)
    ctrl = {p['colour']: p['controller'] for p in req['cfg']['players']}
    assert ctrl == {'blue': 'robot', 'yellow': 'human', 'white': 'robot'}
    assert hub.request_start({'players': 2}) == 'a game is already running'


def test_answer_matches_prompt_id(board):
    hub = ui.Hub(board, BASE)
    got = []
    t = threading.Thread(target=lambda: got.append(hub.ask('make your move > ', 'move')))
    t.start()
    while hub.prompt is None:
        time.sleep(0.01)
    pid = hub.prompt['id']
    assert hub.prompt['map'] and hub.prompt['buttons'][0]['answer'] == ''
    assert not hub.answer(pid + 1, 'x')                       # stale question
    assert hub.answer(pid, '60 64')
    assert not hub.answer(pid, '60 64')                       # double click
    t.join(2)
    assert got == ['60 64'] and hub.prompt is None


# ---- whole games through the HTTP API -------------------------------------------------------
class Client:
    def __init__(self, port):
        self.port = port

    def req(self, method, path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', self.port, timeout=30)
        h = {'Content-Type': 'application/json'}
        h.update(headers or {})
        c.request(method, path, json.dumps(body) if body is not None else None, h)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, data

    def state(self, v=-1):
        return json.loads(self.req('GET', f'/api/state?v={v}')[1])

    def post(self, path, body=None):
        return json.loads(self.req('POST', path, body or {})[1])

    def until(self, cond, timeout=20.0):
        t0, v = time.time(), -1
        while time.time() - t0 < timeout:
            s = self.state(v)
            if cond(s):
                return s
            v = s['version']
        raise AssertionError(f'timed out; last state phase={s["phase"]} prompt={s["prompt"]}')


@pytest.fixture
def served(board):
    """serve() on a free port with the simulator; yields (client, hub, backends)."""
    made = []

    def make_backend(cfg, resume):
        if resume and made:
            return made[-1]
        be = SimBackend(start_position(load_players(cfg, board), board), quiet=True)
        made.append(be)
        return be

    ready = threading.Event()
    box = {}

    def on_ready(srv, hub):
        box['port'], box['hub'] = srv.server_address[1], hub
        ready.set()

    t = threading.Thread(target=ui.serve, daemon=True,
                         args=(board, BASE, make_backend, lambda: None),
                         kwargs=dict(port=0, server_ready=on_ready, max_games=3))
    t.start()
    assert ready.wait(5)
    yield Client(box['port']), box['hub'], made


def test_page_and_board_served(served):
    c, hub, _ = served
    status, page = c.req('GET', '/')
    assert status == 200 and b'<svg id="map"' in page
    b = json.loads(c.req('GET', '/api/board')[1])
    assert len(b['holes']) == 121 and b['counts'] == [2, 3, 4, 6]
    assert c.state()['phase'] == 'setup'


def test_cross_site_posts_refused(served):
    c, hub, _ = served
    st, _ = c.req('POST', '/api/stop', {}, {'Content-Type': 'text/plain'})
    assert st == 403
    st, _ = c.req('POST', '/api/stop', {}, {'Origin': 'http://evil.example'})
    assert st == 403


def test_human_game_click_moves_illegal_force_and_stop(served):
    c, hub, made = served
    assert c.post('/api/start', {'action': 'new', 'players': 2, 'humans': ['red']})['ok']
    # blue (robot) moves first, then red's question with the legal moves on the map
    s = c.until(lambda s: s['prompt'] and s['prompt']['kind'] == 'move')
    g = s['game']
    assert g['turn'] == 1 and g['current'] == 'red' and g['current_human']
    assert g['last']['player'] == 'blue' and len(g['position']) == 20
    assert g['legal'] and all(g['position'][a] == 'red' for a in g['legal'])
    # a legal move from the map: the robot makes it, the turn passes
    a = next(iter(g['legal']))
    b, path = next(iter(g['legal'][a].items()))
    assert c.post('/api/answer', {'id': s['prompt']['id'], 'text': ' '.join(map(str, path))})['ok']
    s = c.until(lambda s: s['prompt'] and s['game']['turn'] == 3)
    assert s['game']['position'].get(b) == 'red' and a not in s['game']['position']
    assert made[-1].truth.get(int(b)) == 'red'                # the simulated robot moved it
    # an illegal move: reported, then forced
    g = s['game']
    reds = [h for h, col in g['position'].items() if col == 'red']
    empty = next(h for h in range(121) if str(h) not in g['position']
                 and all(str(h) not in g['legal'].get(r, {}) for r in reds))
    c.post('/api/answer', {'id': s['prompt']['id'], 'text': f'{reds[0]} {empty}'})
    s = c.until(lambda s: s['prompt'] and s['prompt']['kind'] == 'illegal_typed')
    assert any('ILLEGAL' in entry['text'] for entry in s['log']
               if entry['seq'] >= s['prompt']['log_from'])
    assert [b['answer'] for b in s['prompt']['buttons']] == ['force']
    c.post('/api/answer', {'id': s['prompt']['id'], 'text': 'force'})
    s = c.until(lambda s: s['prompt'] and s['game']['turn'] == 5)
    assert s['game']['forced'] == [3] and s['game']['position'].get(str(empty)) == 'red'
    # hint, then stop at the question
    assert c.post('/api/hint')['ok']
    s = c.state()
    assert s['hint']['turn'] == 5 and len(s['hint']['path']) >= 2
    assert c.post('/api/stop')['ok']
    s = c.until(lambda s: s['phase'] == 'stopped')
    assert s['can_resume'] and s['prompt'] is None
    # resume: same players, position from a fresh (simulated) scan
    assert c.post('/api/start', {'action': 'resume'})['ok']
    s = c.until(lambda s: s['prompt'] and s['prompt']['kind'] == 'move')
    assert s['game']['position'] == {str(h): col for h, col in made[-1].truth.items()}


def test_robot_only_game_runs_to_the_end(served, board):
    c, hub, _ = served
    hub.base_cfg['rules'] = {'pieces_stay_in_goal': True, 'max_turns': 12}
    assert c.post('/api/start', {'action': 'new', 'players': 3, 'humans': []})['ok']
    s = c.until(lambda s: s['phase'] == 'over')
    assert s['game']['turn'] == 12 and 'max_turns' in s['message']
    assert not s['can_resume']
    # next game from the result screen
    assert c.post('/api/start', {'action': 'new', 'players': 2, 'humans': []})['ok']
    c.until(lambda s: s['phase'] in ('playing', 'over'))
    c.post('/api/stop')
    c.until(lambda s: s['phase'] in ('stopped', 'over'))


def test_scan_flags_show_disagreement(board):
    """A scan that differs from the game marks those holes; a robot move clears the flags."""
    cfg = ui.multiplayer_cfg(BASE, 2, human_colours=['red'])
    hub = ui.Hub(board, BASE)
    truth = start_position(load_players(cfg, board), board)
    be = ui.UiBackend(SimBackend(truth, quiet=True), hub)
    orch = ui.UiOrchestrator(board, cfg, be, hub)
    red = next(h for h, col in truth.items() if col == 'red')
    be.inner.truth.pop(red)
    be.scan()
    orch._publish()
    assert hub.game['scan']['disagree'] == {str(red): ['red', None]}
    hub.set_robot({'from': 1, 'to': 2, 'stage': 'x', 'attempt': 1})
    assert hub.game['scan']['disagree'] == {}


def test_violation_prompts_offer_the_robot_undo():
    answers = {k: [b[1] for b in v['buttons']] for k, v in ui.KINDS.items()}
    assert answers['illegal_hand'] == ['', 'undo', 'force']     # fix / robot fixes / force
    for k in ('board_changed', 'obstacle_moved', 'put_back', 'verify_fix', 'verify_obstacle'):
        assert 'undo' in answers[k]
    assert 'ignore' in answers['obstacle_moved'] and 'ignore' in answers['verify_obstacle']
