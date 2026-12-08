"""Gripper width mapping and the Robotiq URCap socket protocol, against a fake server."""

import re
import socket
import threading

import pytest

from cc_tools import gripper as gm

CFG = {'stroke_m': 0.050,
       'states': {'open_width_m': 'auto', 'closed_width_m': 0.018, 'speed': 0.5, 'force': 0.1},
       'calibration': {'reg_open': 0, 'reg_closed': 255, 'width_open_m': 0.050,
                       'width_closed_m': 0.0}}
BALL_REG = round((0.050 - 0.0254) / 0.050 * 255)   # where the jaws meet a 25.4 mm ball


class FakeHandE:
    """Fake URCap gripper server: jaws jump to the target, or stop on a ball."""

    def __init__(self, ball=False):
        self.vars = {'ACT': 1, 'GTO': 1, 'STA': 3, 'OBJ': 3, 'POS': 0, 'PRE': 0, 'FLT': 0,
                     'SPE': 0, 'FOR': 0}
        self.ball = ball
        self.log = []
        self.srv = socket.socket()
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        conn, _ = self.srv.accept()
        buf = b''
        while True:
            data = conn.recv(1024)
            if not data:
                return
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                conn.sendall(self._handle(line.decode()))

    def _handle(self, line):
        self.log.append(line)
        if line.startswith('GET '):
            v = line[4:].strip()
            return f'{v} {self.vars[v]}\n'.encode()
        pairs = re.findall(r'([A-Z]{3}) (-?\d+)', line[4:])
        for k, val in pairs:
            self.vars[k] = int(val)
        if dict(pairs).get('GTO') == '1':
            target = self.vars['POS']
            self.vars['PRE'] = target
            if self.ball and target > BALL_REG:
                self.vars['POS'], self.vars['OBJ'] = BALL_REG, 2
            else:
                self.vars['OBJ'] = 3
        return b'ack'


def test_width_map_round_trip():
    m = gm.WidthMap(3, 228, 0.0505, 0.0002)
    for w in (0.0, 0.018, 0.0254, 0.0334, 0.050):
        assert abs(m.width(m.reg(w)) - w) < 0.0002
    assert m.reg(-1) == 255 and m.reg(1) == 0   # clipped to the register range


def test_open_uses_board_open_width_and_close_holds_ball():
    srv = FakeHandE(ball=True)
    g = gm.Gripper(gm.RobotiqSocket('127.0.0.1', srv.port), CFG, open_width_default=0.0334)
    st = g.open()
    assert st['target_reg'] == round((0.050 - 0.0334) / 0.050 * 255)   # not fully open (0)
    assert st['obj'] == 3 and abs(st['width_m'] - 0.0334) < 0.0002
    st = g.close()
    assert st['held'] and st['obj'] == 2
    assert abs(st['width_m'] - 0.0254) < 0.0002
    # low force and half speed were sent with the move, GTO last
    move = [line for line in srv.log if line.startswith('SET POS')][-1]
    assert move.endswith('GTO 1') and 'FOR 26' in move and 'SPE 128' in move


def test_close_without_ball_is_not_held():
    srv = FakeHandE(ball=False)
    g = gm.Gripper(gm.RobotiqSocket('127.0.0.1', srv.port), CFG, open_width_default=0.0334)
    st = g.close()
    assert not st['held'] and abs(st['width_m'] - 0.018) < 0.0002   # stops short of fully shut


def test_not_activated_refuses_to_move():
    srv = FakeHandE()
    srv.vars['STA'] = 0
    g = gm.Gripper(gm.RobotiqSocket('127.0.0.1', srv.port), CFG, open_width_default=0.0334)
    with pytest.raises(gm.GripperError):
        g.open()


def test_bad_state_widths_rejected():
    cfg = dict(CFG, states={'open_width_m': 0.020, 'closed_width_m': 0.030})
    with pytest.raises(ValueError):
        gm.Gripper(None, cfg)
    cfg = dict(CFG, states={'open_width_m': 0.060})
    with pytest.raises(ValueError):
        gm.Gripper(None, cfg)
