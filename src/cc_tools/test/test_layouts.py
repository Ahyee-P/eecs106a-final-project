import os

import pytest
import yaml

from cc_tools import layouts as lay

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'cc_bringup', 'config',
                   'session_layouts.yaml')
COLOURS = {'black', 'white', 'red', 'yellow', 'green', 'blue'}


@pytest.fixture(scope='module')
def cfg():
    with open(CFG, encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def built(cfg, board):
    return lay.build_layouts(cfg, board)


def test_start_layout(built, board):
    st = built['start']['state']
    assert len(st) == 60
    for c in COLOURS:
        assert sum(v == c for v in st.values()) == 10
    assert st[board.triangles['tri_090'][0]] == 'black'


def test_moves_reproduce_state(built):
    for name, L in built.items():
        if not name.startswith('mixed'):
            continue
        st = dict(built[L['base']]['state'])
        for a, b in L['moves']:
            assert a in st and b not in st
            st[b] = st.pop(a)
        assert st == L['state']


def test_mixed_layouts_have_all_colours_in_centre(built, board):
    in_tri = {h for ids in board.triangles.values() for h in ids}
    centre = {v for h, v in built['mixed_3']['state'].items() if h not in in_tri}
    assert centre == COLOURS


def test_hard_cases(built, board):
    st = built['hard_cases']['state']
    assert all(n in st for n in board.neighbours(60))
    assert 42 not in st and all(n in st for n in board.neighbours(42))


def test_deterministic(cfg, board):
    a = lay.build_layouts(cfg, board)
    b = lay.build_layouts(cfg, board)
    assert a['mixed_3']['state'] == b['mixed_3']['state']


def test_render_has_121_cells(built, board):
    txt = lay.render_ascii(board, built['start']['state'])
    assert sum(txt.count(ch) for ch in 'KWRYGB.') == 121


def test_too_many_balls_rejected(board):
    cfg = {'colours': ['black'], 'start_colours': {}, 'balls_per_colour': 1,
           'layouts': [{'name': 'x', 'base': 'empty', 'place': {1: 'black', 2: 'black'}}]}
    with pytest.raises(lay.LayoutError):
        lay.build_layouts(cfg, board)
