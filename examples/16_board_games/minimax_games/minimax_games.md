\page bitrl_example_minimax_games Solving Connect2 and tic-tac-toe with minimax

Small board games can be solved exactly: minimax finds the value of every position, a win, a draw
or a loss for the player to move with best play on both sides. This example solves Connect2 and
tic-tac-toe, and plays the perfect player it gives against a random one. The AlphaZero examples
measure what they learn against this player.

## What you need

Nothing beyond bitrl. The
<a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_alphazero_guide.html">AlphaZero guide</a>
explains two-player games and minimax.

## The games

Both games are m,n,k-games,
\ref bitrl::envs::board_games::MNKGame "MNKGame": on a board of m rows and n columns the players
take turns to put a stone in an empty cell, and the first with k stones in a line wins.
Tic-tac-toe, \ref bitrl::envs::board_games::TicTacToe "TicTacToe", is the 3,3,3-game; Connect2,
\ref bitrl::envs::board_games::Connect2Game "Connect2Game", is the 1,4,2-game, the rules of
\ref bitrl_example_connect2. Each satisfies
\ref bitrl::envs::board_games::two_player_game "two_player_game", the interface that the solvers and
players use: a position is a value, copied to try a move; its legal moves, play(), whether it is
over and its outcome are all seen from the player to move.

## Minimax

\ref bitrl::rl::games::Minimax "Minimax" computes the value of a position in its negamax form: the
best, over the legal moves, of minus the value of the position each leads to, for the opponent who
moves there. Every position is solved once and stored by its key.
\ref bitrl::rl::games::MinimaxPlayer "MinimaxPlayer" plays one of the moves that keep the value,
at random, and \ref bitrl::rl::games::RandomPlayer "RandomPlayer" any legal move. A game between
two players is \ref bitrl::rl::games::play_game "play_game", and a series of them
\ref bitrl::rl::games::play_match "play_match".

## Run it

```
./minimax_games [--games 10000]
```

It takes a third of a second.

## What it shows

Connect2 is a win for the first player, by starting in one of the middle cells: the opponent cannot
block both of its neighbours. A start in a corner only draws.

```
Connect2: four cells in a row, two side by side win
  value for the first player: win
  the value of each first move:
     draw   win   win  draw
```

Tic-tac-toe is a draw. 4,520 positions can be reached where the game goes on, and 958 more where it
is over, 5,478 in all. Every first move draws, but after a first move in a corner only one reply
does: the centre. Every other loses.

```
Tic-tac-toe
  value for the first player: draw
  positions where the game goes on: 4520
  the value of each first move:
     draw  draw  draw
     draw  draw  draw
     draw  draw  draw
  after x in a corner, the value of each reply for o:
        x  loss  loss
     loss  draw  loss
     loss  loss  loss
```

In 10,000 games each, the perfect player never loses. Against a random player it wins every game of
Connect2 it starts and 96.8% of the games of tic-tac-toe it starts, and 77.8% of those it plays
second. Two random players show how much moving first is worth: in tic-tac-toe the first wins 58.0%
of the games and the second 29.5%. Two perfect players always draw tic-tac-toe.

```
Connect2
  random   first, random   second: first won  49.8%, drew  33.7%, lost  16.5%
  minimax  first, random   second: first won 100.0%, drew   0.0%, lost   0.0%
  random   first, minimax  second: first won  33.1%, drew  42.4%, lost  24.4%
  minimax  first, minimax  second: first won 100.0%, drew   0.0%, lost   0.0%
Tic-tac-toe
  random   first, random   second: first won  58.0%, drew  12.5%, lost  29.5%
  minimax  first, random   second: first won  96.8%, drew   3.2%, lost   0.0%
  random   first, minimax  second: first won   0.0%, drew  22.2%, lost  77.8%
  minimax  first, minimax  second: first won   0.0%, drew 100.0%, lost   0.0%
```

A random player that starts Connect2 in the middle has a won game, and wins it if it then takes the
right one of the two cells left open; it does so in a third of its games against the perfect player.

## The code

\include minimax_games/minimax_games.cpp
