from cc_game.cheats import describe, match_changes, plan_restore


def apply_plan(state, moves):
    s = dict(state)
    for a, b in moves:
        assert a in s and b not in s, f'{a} -> {b} on {s}'       # each lands in an empty hole
        s[b] = s.pop(a)
    return s


def test_match_single_move(rules):
    ch = match_changes({1: 'red', 2: 'blue'}, {5: 'red', 2: 'blue'}, rules.distance)
    assert ch.single_move and ch.moves == [(1, 5, 'red')]


def test_match_added_removed_and_swap(rules):
    before = {1: 'red', 2: 'blue', 3: 'red'}
    after = {1: 'blue', 2: 'red', 40: 'green'}       # 1 and 2 swapped, 3 gone, green added
    ch = match_changes(before, after, rules.distance)
    assert sorted(ch.moves) == [(1, 2, 'red'), (2, 1, 'blue')]
    assert ch.removed == [(3, 'red')] and ch.added == [(40, 'green')]
    kinds, lines = describe(ch, 'red', {'red', 'blue'})
    assert set(kinds) == {'multiple_moves', 'other_player_ball', 'ball_removed', 'ball_added'}
    assert len(lines) == 4


def test_describe_obstacle_and_replaced_ball(rules):
    ch = match_changes({7: 'black', 9: 'red'}, {8: 'black', 9: 'blue'}, rules.distance)
    kinds, lines = describe(ch, 'red', {'red', 'blue'})
    assert 'obstacle_moved' in kinds and 'ball_added' in kinds and 'ball_removed' in kinds
    assert any('replaced' in ln for ln in lines)


def test_restore_simple_and_chain(rules, board):
    target = {1: 'red', 2: 'red'}
    current = {2: 'red', 5: 'red'}                      # 1 went to 5 (or 2 -> 5 and 1 -> 2)
    plan = plan_restore(current, target, rules.distance, board.num_holes)
    assert not plan.by_hand and apply_plan(current, plan.moves) == target


def test_restore_swap_needs_a_parking_hole(rules, board):
    target = {1: 'red', 2: 'blue'}
    current = {1: 'blue', 2: 'red'}
    plan = plan_restore(current, target, rules.distance, board.num_holes)
    assert len(plan.moves) == 3 and not plan.by_hand
    assert apply_plan(current, plan.moves) == target


def test_restore_leaves_added_and_missing_to_the_human(rules, board):
    target = {1: 'red', 2: 'blue'}
    current = {2: 'green', 30: 'blue'}                  # red gone, green on blue's hole
    plan = plan_restore(current, target, rules.distance, board.num_holes)
    assert plan.extra == [(2, 'green')] and plan.missing == [(1, 'red')]
    assert plan.blocked == [(30, 2)] and plan.moves == []
