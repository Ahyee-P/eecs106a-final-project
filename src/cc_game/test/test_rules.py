import pytest

from cc_board.board import AXIAL_DIRECTIONS


def at(board, h, *steps):
    """Hole reached from h by the given direction indices (0..5)."""
    q, r = board.axial[h]
    for d in steps:
        q, r = q + AXIAL_DIRECTIONS[d][0], r + AXIAL_DIRECTIONS[d][1]
    hid = board.id_from_axial(q, r)
    assert hid is not None
    return hid


def test_board_graph(board, rules):
    assert rules.n == 121
    counts = [len(rules.neighbours(h)) for h in range(121)]
    assert counts[60] == 6
    assert counts[0] == 2                       # star tip
    assert min(counts) == 2 and max(counts) == 6
    for h in range(121):                         # symmetric adjacency
        for n in rules.neighbours(h):
            assert h in rules.neighbours(n)
    assert rules.distance(0, 120) == 16          # tip to opposite tip
    assert rules.distance(60, 60) == 0


def test_steps_from_isolated_ball(rules):
    moves = rules.piece_moves({60: 'red'}, 60)
    assert sorted(moves) == sorted(rules.neighbours(60))
    assert all(len(p) == 2 for p in moves.values())


def test_single_jump_and_blocked_jump(board, rules):
    a, over, land = 60, at(board, 60, 0), at(board, 60, 0, 0)
    moves = rules.piece_moves({a: 'red', over: 'blue'}, a)
    assert moves[land] == [a, land]
    assert over not in moves                     # occupied
    blocked = rules.piece_moves({a: 'red', over: 'blue', land: 'green'}, a)
    assert land not in blocked


def test_jump_chain_and_no_revisit(board, rules):
    # a -> (over o1) -> b -> (over o2) -> c, turning 60 degrees
    a = 60
    o1, b = at(board, a, 0), at(board, a, 0, 0)
    o2, c = at(board, b, 1), at(board, b, 1, 1)
    state = {a: 'red', o1: 'x', o2: 'y'}
    moves = rules.piece_moves(state, a)
    assert moves[c] == [a, b, c]
    ok, _ = rules.is_legal(state, 'red', [a, b, c])
    assert ok
    ok, why = rules.is_legal(state, 'red', [a, c])   # end-points only: also accepted
    assert ok
    # a chain never ends on its start and never revisits a hole
    for path in moves.values():
        assert path[-1] != a and len(set(path)) == len(path)


def test_ring_does_not_loop(board, rules):
    # six balls around 60: from any outside hole, jump chains around the ring must terminate
    ring = rules.neighbours(60)
    state = {h: 'x' for h in ring}
    start = at(board, 60, 0, 0)
    state[start] = 'red'
    moves = rules.piece_moves(state, start)
    for path in moves.values():
        assert len(set(path)) == len(path)
    assert start not in moves


def test_step_cannot_continue(board, rules):
    a, b, o, c = 60, at(board, 60, 0), at(board, 60, 0, 0), at(board, 60, 0, 0, 0)
    state = {a: 'red', o: 'x'}
    ok, why = rules.is_legal(state, 'red', [a, b, c])
    assert not ok


def test_illegal_moves(board, rules):
    state = {60: 'red', 61: 'blue'}
    assert not rules.is_legal(state, 'red', [60])[0]
    assert not rules.is_legal(state, 'red', [61, 62])[0]          # not red
    assert not rules.is_legal(state, 'red', [60, 61])[0]          # occupied
    assert not rules.is_legal(state, 'red', [60, 0])[0]           # too far
    assert not rules.is_legal(state, 'red', [60, 999])[0]


def test_pieces_stay_in_goal(board):
    from cc_game.rules import Rules
    goal = 'tri_270'
    inside = sorted(board.triangles[goal])
    h = next(x for x in inside if any(n not in board.triangles[goal]
                                      for n in board.neighbours(x)))
    out = next(n for n in board.neighbours(h) if n not in board.triangles[goal])
    strict, loose = Rules(board, True), Rules(board, False)
    assert out not in strict.piece_moves({h: 'red'}, h, goal)
    assert out in loose.piece_moves({h: 'red'}, h, goal)
    assert out in strict.piece_moves({h: 'red'}, h, 'tri_090')   # not its goal


def test_win_detection_and_spoiler_rule(board, rules):
    goal = 'tri_270'
    holes = sorted(board.triangles[goal])
    full = {h: 'red' for h in holes}
    assert rules.has_won(full, 'red', goal)
    missing = dict(full)
    del missing[holes[0]]
    assert not rules.has_won(missing, 'red', goal)
    spoiled = dict(full)
    spoiled[holes[0]] = 'blue'                   # opponent parked in red's goal
    assert rules.has_won(spoiled, 'red', goal)
    assert not rules.has_won({h: 'blue' for h in holes}, 'red', goal)


def test_infer_move(board, rules):
    a, b = 60, at(board, 60, 0)
    before = {a: 'red', 70: 'blue'}
    after = {b: 'red', 70: 'blue'}
    path, msg = rules.infer_move(before, after, 'red')
    assert path == [a, b], msg
    assert rules.infer_move(before, before, 'red')[0] is None
    assert rules.infer_move(before, {b: 'blue', 70: 'blue'}, 'red')[0] is None   # misread
    far = {0: 'red', 70: 'blue'}
    path, msg = rules.infer_move(before, far, 'red')
    assert path is None and 'illegal' in msg
    two = {b: 'red'}
    assert rules.infer_move(before, two, 'red')[0] is None                      # blue vanished


def test_infer_jump_chain_returns_full_path(board, rules):
    a = 60
    o1, b = at(board, a, 0), at(board, a, 0, 0)
    o2, c = at(board, b, 1), at(board, b, 1, 1)
    before = {a: 'red', o1: 'x', o2: 'y'}
    after = {c: 'red', o1: 'x', o2: 'y'}
    path, _ = rules.infer_move(before, after, 'red')
    assert path == [a, b, c]


def test_apply_does_not_mutate(rules):
    s = {1: 'red'}
    t = rules.apply(s, [1, 3])
    assert s == {1: 'red'} and t == {3: 'red'}


@pytest.mark.parametrize('n', [2, 3, 4, 6])
def test_start_position_counts(board, n):
    from cc_game.players import load_players, start_position
    from cc_game.sim import all_robot_cfg
    players = load_players(all_robot_cfg(n), board)
    pos = start_position(players, board)
    assert len(pos) == 10 * n
