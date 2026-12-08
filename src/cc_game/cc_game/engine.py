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
        self.state = dict(position) if position is not None else start_position(self.players,
                                                                              board)
        self.turn = 0                  # number of moves made
        self.history = []              # (player name, path)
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

    def play(self, path):
        """Apply a move for the current player (validated). Returns the winner or None."""
        if self.winner is not None:
            raise RuntimeError(f'game over: {self.winner.name} won')
        p = self.current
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
