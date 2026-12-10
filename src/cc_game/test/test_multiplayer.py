"""Multiplayer set-up (2/3/4/6 players), the start-up prompt, and fixed non-player balls."""

import pytest

from cc_game import greedy
from cc_game.backends import SimBackend
from cc_game.orchestrator import Orchestrator
from cc_game.play import ask_players
from cc_game.players import (ConfigError, load_players, multiplayer_cfg, seat_colours,
                             seat_triangles, start_position)

BASE = {'first_triangle': 'tri_150', 'orchestrator': {'scan_retries': 1}}


@pytest.mark.parametrize('n', [2, 3, 4, 6])
def test_colours_follow_the_board_and_black_only_for_six(board, n):
    cfg = multiplayer_cfg(BASE, n)
    players = load_players(cfg, board)
    colours = [p.colour for p in players]
    assert len(set(colours)) == n
    assert ('black' in colours) == (n == 6)
    assert players[0].is_robot and players[0].start == 'tri_150' and players[0].colour == 'blue'
    assert all(not p.is_robot for p in players[1:])
    # each seat plays the colour that starts in its star point on the real board
    if n < 6:
        assert all(c == {'tri_150': 'blue', 'tri_330': 'red', 'tri_270': 'yellow',
                         'tri_030': 'white', 'tri_210': 'green'}[p.start]
                   for p, c in zip(players, colours))


def test_black_seat_gets_a_spare_colour_below_six():
    tris = seat_triangles(2, 'tri_090')          # an odd first triangle that lands on black
    cols = seat_colours(tris)
    assert 'black' not in cols and len(set(cols)) == 2


def test_robot_seats_and_names(board):
    cfg = multiplayer_cfg(BASE, 4, robot_seats=[1, 3])
    players = load_players(cfg, board)
    assert [p.name for p in players] == ['robot', 'human1', 'robot2', 'human2']
    assert [p.is_robot for p in players] == [True, False, True, False]
    assert [p.name for p in load_players(multiplayer_cfg(BASE, 3, []), board)] == \
        ['human1', 'human2', 'human3']


def test_bad_counts_are_rejected():
    with pytest.raises(ConfigError):
        multiplayer_cfg(BASE, 5)
    with pytest.raises(ConfigError):
        multiplayer_cfg(BASE, 3, robot_seats=[4])


def test_human_colours(board):
    cfg = multiplayer_cfg(BASE, 4, human_colours=['red', 'GREEN'])
    players = load_players(cfg, board)
    assert [(p.colour, p.controller) for p in players] == \
        [('blue', 'robot'), ('green', 'human'), ('red', 'human'), ('white', 'robot')]
    assert players[1].label == 'green (human)' and players[0].label == 'blue (robot)'
    assert all(p.is_robot for p in load_players(multiplayer_cfg(BASE, 3, human_colours=[]),
                                                board))
    with pytest.raises(ConfigError):
        multiplayer_cfg(BASE, 2, human_colours=['black'])      # black only with 6


def scripted(answers):
    it = iter(answers)
    out = []
    return (lambda prompt: (out.append(('ask', prompt)), next(it))[1]), out


def test_prompt_colours_summary_and_go(board):
    ask, out = scripted(['5', '4', 'purple', 'black', 'Red, green', 'maybe', 'go'])
    said = []
    cfg = ask_players(BASE, ask=ask, say=said.append)
    assert [(p['colour'], p['controller']) for p in cfg['players']] == \
        [('blue', 'robot'), ('green', 'human'), ('red', 'human'), ('white', 'robot')]
    text = '\n'.join(said)
    assert 'not in this game' in text                           # purple, and black with 4
    assert '4 players' in text
    assert 'human-controlled: green, red' in text and 'robot-controlled: blue, white' in text
    assert any('"go"' in p for _, p in out)                     # asked for go, "maybe" refused


def test_prompt_none_means_all_robot_and_back(board):
    ask, _ = scripted(['2', 'red', 'back', '6', 'none', 'go'])
    said = []
    cfg = ask_players(BASE, ask=ask, say=said.append)
    assert len(cfg['players']) == 6 and all(p['controller'] == 'robot' for p in cfg['players'])
    assert 'black' in [p['colour'] for p in cfg['players']]
    assert 'human-controlled: none' in '\n'.join(said)


def test_prompt_quit_before_go():
    ask, _ = scripted(['2', 'red', 'q'])
    with pytest.raises(SystemExit):
        ask_players(BASE, ask=ask, say=lambda _: None)


def test_command_line_values_and_no_confirm():
    ask, out = scripted([])
    cfg = ask_players(BASE, ask=ask, say=lambda _: None, n=3, humans=['yellow'], confirm=False)
    assert [p['controller'] for p in cfg['players']] == ['robot', 'human', 'robot']
    assert not out
    ask, out = scripted(['white', 'go'])                         # bad --humans -> asked instead
    cfg = ask_players(BASE, ask=ask, say=lambda _: None, n=3, humans=['red'])
    assert [p['colour'] for p in cfg['players'] if p['controller'] == 'human'] == ['white']


def scripted_humans(orch_ref):
    def act(backend):
        g = orch_ref[0].game
        p = g.current
        path = greedy.choose_move(g.rules, backend.truth, p.colour, p.goal, seed=7)
        backend.human_move(path[0], path[-1])
        return ''
    return act


@pytest.mark.parametrize('n', [3, 4, 6])
def test_multiplayer_game_runs(board, n):
    cfg = multiplayer_cfg(BASE, n, human_colours=seat_colours(seat_triangles(n))[1:])
    truth = start_position(load_players(cfg, board), board)
    ref = []
    be = SimBackend(truth, scripted_answers=[scripted_humans(ref) for _ in range(3 * n)],
                    quiet=True)
    orch = Orchestrator(board, cfg, be)
    ref.append(orch)
    orch.run(max_turns=3 * n)
    assert orch.game.turn == 3 * n and orch.game.state == be.truth
    assert len(be.moves) == 3                                   # the robot's turns only


def test_unused_colours_are_fixed_obstacles(board):
    """2 players with the other four colours' balls still on the board: they are obstacles
    and their scan flicker is ignored."""
    cfg = multiplayer_cfg(BASE, 2)
    players = load_players(cfg, board)
    truth = start_position(players, board)
    used = {p.start for p in players}
    others = {h: c for t, c in [('tri_090', 'black'), ('tri_030', 'white'),
                                ('tri_270', 'yellow'), ('tri_210', 'green')]
              if t not in used for h in board.triangles[t]}
    truth.update(others)
    be = SimBackend(truth, scripted_answers=[], quiet=True)
    orch = Orchestrator(board, cfg, be)
    orch.init()
    assert orch.game.state == truth                             # obstacles adopted
    assert any('fixed obstacles' in s[1] for s in be.log if s[0] == 'say')
    # a robot move never lands on an obstacle, and black flicker is ignored
    real = be.scan
    flicker_hole = next(h for h, c in others.items() if c == 'black')

    def flicker():
        st, unk = real()
        st.pop(flicker_hole)
        return st, unk
    be.scan = flicker
    rec = orch.robot_turn(orch.game.current)
    assert rec['verify'] == 'ok' and rec['move'][1] not in others


def test_six_players_black_is_a_player(board):
    cfg = multiplayer_cfg(BASE, 6)
    orch = Orchestrator(board, cfg, SimBackend({}, scripted_answers=[], quiet=True))
    assert 'black' in orch.playing
    ref = dict(orch.game.state)
    h = next(h for h, c in ref.items() if c == 'black')
    scanned = dict(ref)
    scanned.pop(h)
    assert orch._fixed_balls(scanned, ref) == scanned            # black changes count now
