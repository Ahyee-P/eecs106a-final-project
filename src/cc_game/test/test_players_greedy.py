import pytest

from cc_game import greedy
from cc_game.players import ConfigError, load_players
from cc_game.sim import all_robot_cfg, run_game, simulate


def cfg(players, **kw):
    d = {'players': players}
    d.update(kw)
    return d


def test_standard_seatings(board):
    two = load_players(all_robot_cfg(2, first='tri_150'), board)
    assert [p.start for p in two] == ['tri_150', 'tri_330']
    assert [p.goal for p in two] == ['tri_330', 'tri_150']
    three = load_players(all_robot_cfg(3, first='tri_090'), board)
    assert [p.start for p in three] == ['tri_090', 'tri_210', 'tri_330']
    four = load_players(all_robot_cfg(4, first='tri_030'), board)
    assert [p.start for p in four] == ['tri_030', 'tri_090', 'tri_210', 'tri_270']
    six = load_players(all_robot_cfg(6), board)
    assert len({p.start for p in six}) == 6


def test_repo_game_yaml_is_valid(board):
    import os

    import yaml
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', '..', 'cc_bringup', 'config', 'game.yaml')) as f:
        players = load_players(yaml.safe_load(f), board)
    assert any(p.is_robot for p in players) and any(not p.is_robot for p in players)


@pytest.mark.parametrize('bad', [
    cfg([{'colour': 'red'}]),                                                  # 1 player
    cfg([{'colour': c} for c in ('red', 'blue', 'green', 'black', 'white')]),  # 5, no seating
    cfg([{'colour': 'red'}, {'colour': 'red'}]),                               # same colour
    cfg([{'colour': 'pink'}, {'colour': 'red'}]),                              # bad colour
    cfg([{'colour': 'red', 'controller': 'cat'}, {'colour': 'blue'}]),
    cfg([{'colour': 'red', 'triangle': 'tri_090'}, {'colour': 'blue'}]),       # partial
    cfg([{'colour': 'red', 'triangle': 'tri_090'}, {'colour': 'blue', 'triangle': 'tri_090'}]),
    cfg([{'colour': 'red'}, {'colour': 'blue'}], first_triangle='tri_000'),
])
def test_invalid_configs(board, bad):
    with pytest.raises(ConfigError):
        load_players(bad, board)


def test_five_players_with_explicit_triangles(board):
    tris = ['tri_030', 'tri_090', 'tri_150', 'tri_210', 'tri_270']
    cols = ['red', 'blue', 'green', 'black', 'white']
    ps = load_players(cfg([{'colour': c, 'triangle': t} for c, t in zip(cols, tris)]), board)
    assert [p.start for p in ps] == tris


def test_greedy_prefers_biggest_progress(board, rules):
    # red goes to tri_270 (tip 120). A jump straight toward the tip beats a step.
    goal, tip = 'tri_270', greedy.goal_tip(rules, 'tri_270')
    a = 60
    toward = min(rules.neighbours(a), key=lambda n: rules.distance(n, tip))
    land = next(e for e, p in rules.piece_moves({a: 'r', toward: 'x'}, a).items()
                if len(p) == 2 and e not in rules.neighbours(a))
    state = {a: 'red', toward: 'blue'}
    path = greedy.choose_move(rules, state, 'red', goal)
    assert path[-1] == land
    assert rules.distance(land, tip) == rules.distance(a, tip) - 2


def test_greedy_rearmost_tiebreak(board, rules):
    goal, tip = 'tri_270', greedy.goal_tip(rules, 'tri_270')
    # two isolated red balls, each can step 1 closer; the one farther from the goal moves
    near, far = 60, 16
    path = greedy.choose_move(rules, {near: 'red', far: 'red'}, 'red', goal)
    assert path[0] == far
    assert rules.distance(far, tip) > rules.distance(near, tip)


def test_greedy_backward_only_when_forced(board, rules):
    goal, tip = 'tri_270', greedy.goal_tip(rules, 'tri_270')
    # red on the goal tip of tri_090's opposite... put a red ball on its own goal's tip with
    # pieces_stay_in_goal off: every move goes backward
    from cc_game.rules import Rules
    loose = Rules(board, pieces_stay_in_goal=False)
    path = greedy.choose_move(loose, {tip: 'red'}, 'red', goal)
    assert path is not None
    assert loose.distance(path[-1], tip) > 0
    # with a forward option available it is never chosen
    state = {tip: 'red', 60: 'red'}
    path = greedy.choose_move(loose, state, 'red', goal)
    assert path[0] == 60


def test_greedy_is_deterministic(board, rules):
    state = {h: 'red' for h in board.triangles['tri_090']}
    a = greedy.choose_move(rules, state, 'red', 'tri_270', seed=3)
    b = greedy.choose_move(rules, state, 'red', 'tri_270', seed=3)
    assert a == b


def test_explain_runs(board, rules):
    state = {h: 'red' for h in board.triangles['tri_090']}
    txt = greedy.explain(rules, state, 'red', 'tri_270')
    assert 'progress' in txt


@pytest.mark.parametrize('n', [2, 3, 4, 6])
def test_headless_games_terminate(board, n):
    g = run_game(board, all_robot_cfg(n, seed=1))
    assert g.winner is not None, f'{n}-player game did not finish in {g.turn} moves'
    assert g.rules.has_won(g.state, g.winner.colour, g.winner.goal)
    assert len(g.state) == 10 * n                       # no ball lost or duplicated


def test_simulate_summary(board):
    res = simulate(board, counts=(2,), games=2)
    assert res[2]['finished'] == 2 and res[2]['mean_moves'] > 50
