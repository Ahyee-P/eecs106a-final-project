import json

from cc_game import greedy
from cc_game.backends import SimBackend
from cc_game.orchestrator import Orchestrator, diff, parse_move
from cc_game.players import load_players, start_position

CFG = {'first_triangle': 'tri_150',
       'players': [{'name': 'robot', 'colour': 'blue', 'controller': 'robot'},
                   {'name': 'human', 'colour': 'red', 'controller': 'human'}],
       'orchestrator': {'scan_retries': 1}}


def human_plays_greedy(orch_ref):
    """Scripted answer: the 'human' moves a ball on the simulated board, then presses Enter."""
    def act(backend):
        g = orch_ref[0].game
        p = g.current
        path = greedy.choose_move(g.rules, backend.truth, p.colour, p.goal, seed=99)
        backend.human_move(path[0], path[-1])
        return ''
    return act


def make(board, answers, **kw):
    truth = start_position(load_players(CFG, board), board)
    be = SimBackend(truth, scripted_answers=answers, quiet=True, **kw)
    return Orchestrator(board, CFG, be), be


def test_parse_move():
    assert parse_move('12 34') == [12, 34]
    assert parse_move('12-34') == [12, 34]
    assert parse_move(' 1, 2, 3 ') == [1, 2, 3]
    assert parse_move('') is None and parse_move('hint') is None and parse_move('5') is None


def test_robot_and_scanned_human_turns(board, tmp_path):
    ref = []
    answers = [human_plays_greedy(ref) for _ in range(5)]
    orch, be = make(board, answers)
    ref.append(orch)
    orch.log_path = str(tmp_path / 'log.jsonl')
    orch.run(max_turns=8)
    g = orch.game
    assert g.turn == 8
    assert g.state == be.truth                                  # game model == real board
    assert len(be.moves) == 4                                   # 4 robot MoveBalls
    recs = [json.loads(line) for line in open(orch.log_path)]
    assert [r['kind'] for r in recs] == ['robot', 'human'] * 4
    assert all(r['verify'] == 'ok' for r in recs if r['kind'] == 'robot')
    assert not any(r['manual_entry'] for r in recs if r['kind'] == 'human')


def illegal_move(orch):
    """A physically possible but illegal move for the current player: (a, b)."""
    g = orch.game
    p = g.current
    legal_ends = {(m[0], m[-1]) for m in g.legal_moves()}
    for a in sorted(h for h, c in g.state.items() if c == p.colour):
        for b in range(g.rules.n):
            if b not in g.state and (a, b) not in legal_ends:
                return a, b
    raise AssertionError('no illegal move found')


def test_typed_human_move_robot_makes_it_after_illegal_retry(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    p = orch.game.current
    legal = orch.game.legal_moves()[0]
    a, b = illegal_move(orch)
    be.answers = [f'{a} {b}', f'{legal[0]} {legal[-1]}']        # illegal first, then legal
    rec = orch.human_turn(p)
    assert rec['manual_entry'] and rec['move'] == [legal[0], legal[-1]]
    assert rec['moved_by'] == 'robot' and not rec['forced'] and rec['verify'] == 'ok'
    assert be.moves[-1] == (legal[0], legal[-1])                # the robot made it
    assert orch.game.state == be.truth
    assert any('ILLEGAL MOVE' in a[1] for a in be.log if a[0] == 'say')


def test_typed_impossible_move_is_rejected(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    legal = orch.game.legal_moves()[0]
    empty = next(h for h in range(board.num_holes) if h not in be.truth)
    be.answers = [f'{empty} {legal[-1]}', f'{legal[0]} {legal[-1]}']
    rec = orch.human_turn(orch.game.current)
    assert rec['move'] == [legal[0], legal[-1]]
    assert any('not possible' in a[1] for a in be.log if a[0] == 'say')


def test_illegal_hand_move_then_corrected(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    a, b = illegal_move(orch)
    legal = orch.game.legal_moves()[0]

    def bad(backend):
        backend.human_move(a, b)
        return ''

    def undo_and_play_legal(backend):
        backend.human_move(b, a)
        backend.human_move(legal[0], legal[-1])
        return ''
    be.answers = [bad, undo_and_play_legal]
    rec = orch.human_turn(orch.game.current)
    assert rec['move'] == [legal[0], legal[-1]] and not rec['forced']
    assert rec['moved_by'] == 'hand' and orch.game.state == be.truth
    assert any('ILLEGAL MOVE' in s[1] for s in be.log if s[0] == 'say')


def test_illegal_hand_move_forced(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    a, b = illegal_move(orch)

    def bad(backend):
        backend.human_move(a, b)
        return ''
    be.answers = [bad, 'force']
    turn = orch.game.turn
    rec = orch.human_turn(orch.game.current)
    assert rec['forced'] and rec['move'] == [a, b] and rec['illegal_reason']
    assert orch.game.state == be.truth and orch.game.forced == [turn]
    # the game goes on: the robot plays from the forced position
    assert orch.robot_turn(orch.game.current)['verify'] == 'ok'


def test_illegal_typed_move_forced_robot_makes_it(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    a, b = illegal_move(orch)
    be.answers = [f'{a} {b}', 'force']
    rec = orch.human_turn(orch.game.current)
    assert rec['forced'] and rec['moved_by'] == 'robot' and rec['verify'] == 'ok'
    assert be.moves[-1] == (a, b) and orch.game.state == be.truth


def test_typed_move_already_made_by_hand(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    legal = orch.game.legal_moves()[0]
    n_moves = len(be.moves)

    def moved_and_typed(backend):
        backend.human_move(legal[0], legal[-1])
        return f'{legal[0]} {legal[-1]}'
    be.answers = [moved_and_typed]
    rec = orch.human_turn(orch.game.current)
    assert rec['moved_by'] == 'hand' and len(be.moves) == n_moves     # robot did not move
    assert orch.game.state == be.truth


def test_unreadable_human_move_falls_back_to_typing(board):
    orch, be = make(board, [])
    orch.init()
    orch.robot_turn(orch.game.current)
    legal = orch.game.legal_moves()[0]
    be.answers = ['', f'{legal[0]} {legal[-1]}']               # nothing moved -> type it
    rec = orch.human_turn(orch.game.current)
    assert rec['manual_entry']
    assert any('could not read' in a[1] for a in be.log if a[0] == 'ask')


def test_robot_grasp_failure_retries_once(board):
    orch, be = make(board, [], fail_prob=0.0)
    orch.init()
    calls = {'n': 0}
    real = be.move_ball

    def flaky(a, b):
        calls['n'] += 1
        if calls['n'] == 1:
            from cc_game.orchestrator import MoveResult
            return MoveResult(False, 9, 'grasp failed')
        return real(a, b)
    be.move_ball = flaky
    rec = orch.robot_turn(orch.game.current)
    assert rec['attempts'] == 2 and rec['verify'] == 'ok'


def test_robot_failure_done_by_hand(board):
    orch, be = make(board, [])
    orch.init()
    from cc_game.orchestrator import MoveResult
    path = orch.game.robot_move()

    def broken(a, b):
        return MoveResult(False, 7, 'execution failed')
    be.move_ball = broken

    def by_hand(backend):
        backend.human_move(path[0], path[-1])
        return 'd'
    be.answers = [by_hand]
    rec = orch.robot_turn(orch.game.current)
    assert rec['move_message'] == 'completed by hand' and rec['verify'] == 'ok'


def test_verify_mismatch_then_accept(board):
    orch, be = make(board, [])
    orch.init()
    real = be.move_ball

    def misplaced(a, b):
        r = real(a, b)
        be.truth[121 - 1 if 120 not in be.truth else 0] = be.truth.pop(b)   # ball ended elsewhere
        return r
    be.move_ball = misplaced
    be.answers = ['accept']
    rec = orch.robot_turn(orch.game.current)
    assert rec['verify'].startswith('accepted')
    assert orch.game.state == be.truth


def test_init_detects_wrong_start_and_stop(board):
    orch, be = make(board, ['q'])
    be.truth.pop(next(iter(be.truth)))
    assert orch.run() is None
    assert any('differs' in s[1] for s in be.log if s[0] == 'say')


def test_unknown_holes_are_filled_from_expected(board):
    orch, be = make(board, [], unreadable_prob=0.3, seed=1)
    orch.scan_retries = 0
    orch.init()
    rec = orch.robot_turn(orch.game.current)
    assert rec['verify'].startswith('ok')


def test_no_perception_mode(board):
    orch, be = make(board, [], perception=False)
    orch.init()
    orch.robot_turn(orch.game.current)
    legal = orch.game.legal_moves()[0]
    be.answers = ['', f'{legal[0]} {legal[-1]}', '']           # Enter = the robot makes it
    rec = orch.human_turn(orch.game.current)
    assert rec['manual_entry'] and rec['moved_by'] == 'robot' and orch.game.state == be.truth
    orch.robot_turn(orch.game.current)
    legal = orch.game.legal_moves()[0]
    be.answers = [f'{legal[0]} {legal[-1]}', 'h']                # moved by hand already
    rec = orch.human_turn(orch.game.current)
    assert rec['moved_by'] == 'hand' and orch.game.state == be.truth


def test_diff():
    assert diff({1: 'a'}, {1: 'a'}) == {}
    assert diff({1: 'a'}, {2: 'a'}) == {1: ('a', None), 2: (None, 'a')}


def test_non_player_balls_never_move(board):
    """Session 2: black (not a player colour) flickered empty <-> black in the scans."""
    orch, be = make(board, [])
    black = [h for h in range(board.num_holes) if h not in be.truth][:3]
    for h in black:
        be.truth[h] = 'black'
    orch.game.state = dict(be.truth)
    flicker = dict(be.truth)
    flicker.pop(black[0])                    # a black ball read as empty
    empty = next(h for h in range(board.num_holes) if h not in be.truth)
    flicker[empty] = 'black'                 # an empty hole read as black
    be.scan = lambda: (dict(flicker), set())
    state, unknown = orch._scan()
    assert state == be.truth and not unknown


def test_same_unknown_holes_stop_rescanning(board):
    orch, be = make(board, [])
    orch.scan_retries = 5
    calls = []

    def scan():
        calls.append(1)
        return {h: c for h, c in be.truth.items() if h != 10}, {10}
    be.scan = scan
    state, unknown = orch._scan()
    assert len(calls) == 2 and unknown == {10} and state == be.truth
