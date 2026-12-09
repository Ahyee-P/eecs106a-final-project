"""Game state machine without hardware: position, turn order, history, winner (pure Python)."""

from cc_game import greedy
from cc_game.players import load_players, start_position
from cc_game.rules import Rules


class Game:
    def __init__(self, board, cfg, position=None):
        rules_cfg = dict(cfg.get('rules') or {})
        self.board = board
        self.rules = Rules(board, rules_cfg.get('pieces_stay_in_goal', True))
        self.players = load_players(cfg, board)
        self.max_turns = int(rules_cfg.get('max_turns', 600))
        self.seed = int(cfg.get('seed', 0))
        if position is None:
            position = start_position(self.players, board)
        self.state = dict(position)
        self.turn = 0                  # number of moves made
        self.history = []              # (player name, path)
        self.forced = []               # turn numbers of illegal moves the operator let stand
        self.last_move = {p.name: None for p in self.players}
        self.winner = None

    @property
    def current(self):
        return self.players[self.turn % len(self.players)]

    def legal_moves(self, player=None):
        p = player or self.current
        return self.rules.legal_moves(self.state, p.colour, p.goal)

    def robot_move(self, player=None):
        p = player or self.current
        return greedy.choose_move(self.rules, self.state, p.colour, p.goal,
                                  self.last_move[p.name], seed=self.seed + self.turn)

    def play(self, path, force=False):
        """Apply a move for the current player. Returns the winner or None.

        The move is validated unless `force` (the operator chose to let an illegal move stand);
        a forced move must still be physically possible: a ball on path[0], path[-1] empty.
        """
        if self.winner is not None:
            raise RuntimeError(f'game over: {self.winner.name} won')
        p = self.current
        if force:
            a, b = path[0], path[-1]
            if a not in self.state or b in self.state or not 0 <= b < self.rules.n:
                raise ValueError(f'cannot force {a} -> {b}: needs a ball on {a} and {b} empty')
            path = [a, b]
            self.forced.append(self.turn)
        else:
            ok, why = self.rules.is_legal(self.state, p.colour, path, p.goal)
            if not ok:
                raise ValueError(why)
            if len(path) == 2:
                path = self.rules.piece_moves(self.state, path[0], p.goal)[path[1]]
        self.state = self.rules.apply(self.state, path)
        self.history.append((p.name, list(path)))
        self.last_move[p.name] = list(path)
        self.turn += 1
        if self.rules.has_won(self.state, p.colour, p.goal):
            self.winner = p
        return self.winner

    def pass_turn(self):
        """A player with no legal move passes (rare; possible when fully blocked)."""
        self.history.append((self.current.name, None))
        self.turn += 1

    @property
    def over(self):
        return self.winner is not None or self.turn >= self.max_turns
