\page bitrl_example_alphazero_games AlphaZero on Connect2 and tic-tac-toe

AlphaZero learns a game from its rules alone, by playing itself: a network suggests moves and values
positions, a tree search guided by it plays better than the network alone, and the network is trained
to predict what the search chose and how its games ended. This example runs it on Connect2 and on
tic-tac-toe, and measures it as it learns against the perfect player of
\ref bitrl_example_minimax_games.

## What you need

Nothing beyond bitrl, and libtorch, which bitrl always uses. The
<a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_alphazero_guide.html">AlphaZero guide</a>
explains the method; \ref bitrl_example_mcts_tic_tac_toe shows the search without a network.

## The method in bitrl

\ref bitrl::rl::games::AlphaZero "AlphaZero" holds two
`PolicyValueNet`s (\ref bitrl::rl::games::PolicyValueNetImpl "PolicyValueNetImpl", in libtorch's
holder), the best so far and a candidate: a fully connected body with two heads, the logits of a policy over the moves and a value through tanh. The
position goes in as two planes, the stones of the player to move and those of the opponent
(`encode()` of \ref bitrl::envs::board_games::MNKGame "MNKGame"). An iteration, its
`on_training_episode`:

1. plays self-play games with the best network: before every move a
   \ref bitrl::rl::games::PUCTSearch "PUCTSearch" with Dirichlet noise at the root, the network's
   priors and values from a \ref bitrl::rl::games::NetworkEvaluator "NetworkEvaluator", and the
   move drawn in proportion to the visits for the first moves, the most visited after them;
2. keeps every position with the search's policy and the game's outcome for the player to move, in
   a buffer of the most recent positions;
3. trains the candidate for a few passes over the buffer, on
   \f$(z - v)^2 - \pi^\top \log p\f$ with Adam and an L2 penalty;
4. with a gate, plays the candidate against the best network and keeps it if it scores 55%; without
   one, always keeps it.

\ref bitrl::rl::RLSerialAgentTrainer "RLSerialAgentTrainer" runs the iterations, with the game's start
as its environment. The example wraps AlphaZero in a learner whose `actions_after_episode_ends`,
a hook the trainer calls after every iteration, records the iteration and every few iterations
measures the player:

- **network best**: the share of the positions where the game goes on in which the network alone,
  its highest prior (\ref bitrl::rl::games::PriorPlayer "PriorPlayer"), plays a move that minimax
  says is optimal;
- **search best**: the same for the search with the network, without noise, as it plays;
- **value error**: the mean distance between the network's value and the exact value;
- games of the search against minimax and a random player, moving first and second.

| | Connect2 | tic-tac-toe |
| - | - | - |
| network | one hidden layer of 32 | two of 64 |
| iterations, self-play games each | 10, 20 | 30, 50 |
| simulations a move | 25 | 50 |
| moves at temperature 1 | 1 | 2 |
| buffer, positions | 1000 | 5000 |
| passes over it, minibatch, Adam's step | 4, 32, 0.01 | 4, 64, 0.001 |
| gate | none | 20 games, 55% |

## Run it

```
./alphazero_games [--game both|connect2|tic_tac_toe] [--iterations N] [--games N]
                  [--simulations N] [--eval-games 50] [--positions 0]
```

The options replace the settings of the table for the games run; `--positions` measures only that
many positions, drawn at random. The whole run takes about 23 seconds on one thread.

## What it shows

### Connect2

Connect2 has 23 positions where the game goes on. The first player wins by starting in a middle
cell, so the search, moving second against minimax, always loses: there is nothing better to learn.

```
  iteration  network best   search best value error  minimax first  minimax second    random first    random second
                                                            (lost)          (lost)    (won / lost)     (won / lost)
          0         78.3%         95.7%       0.786             0%            100%       64% /   0%        24% /  24%
          2         73.9%        100.0%       0.495             0%            100%      100% /   0%        28% /  26%
          4         87.0%         91.3%       0.274             0%            100%      100% /   0%        28% /  26%
          6         87.0%         91.3%       0.226             0%            100%      100% /   0%        28% /  26%
          8         87.0%         95.7%       0.227             0%            100%      100% /   0%        28% /  26%
         10         82.6%         91.3%       0.216             0%            100%      100% /   0%        28% /  26%
```

From the second iteration, 0.1 s of training, the search wins every game it starts, against minimax
and against a random player: it opens in the middle and takes the free neighbour. The network's value
error falls from 0.79 to 0.22, and the search plays an optimal move in all but two or three of the
23 positions. Moving second against a random player, it wins about a quarter of the games, when the
random player opens in a corner and then errs, and loses about a quarter, when the random player
opens in the middle and then takes the right cell: with best play, that is about what the second
player can do.

### Tic-tac-toe

```
  iteration  network best   search best value error  minimax first  minimax second    random first    random second
                                                            (lost)          (lost)    (won / lost)     (won / lost)
          0         55.0%         96.2%       0.931            24%             94%       94% /   0%        68% /   6%
          5         64.4%         95.4%       0.695             0%             48%       88% /   0%        78% /   2%
         10         78.3%         97.5%       0.688             0%             68%       98% /   0%        80% /   2%
         15         85.9%         98.2%       0.624             0%              6%      100% /   0%        80% /   0%
         20         85.7%         97.9%       0.595             0%             22%      100% /   0%        78% /   4%
         25         84.8%         97.4%       0.571             0%             20%      100% /   0%        72% /   8%
         30         84.8%         97.4%       0.571             0%             20%      100% /   0%        72% /   8%
```

and some of the iterations (the policy and value losses of the last pass over the buffer, the
self-play games' mean outcome for the first player, and the gate):

```
  iteration  positions     buffer   policy loss    value loss first's mean        gate  seconds
          1        400        400         2.187         0.595        0.260    63% kept      0.3
          5        413       2041         1.544         0.296        0.280    57% kept      0.4
         10        384       3969         1.410         0.217        0.620      48% no      0.4
         15        422       5000         1.265         0.148        0.240    57% kept      0.4
         20        433       5000         1.062         0.091        0.120      53% no      0.4
         24        440       5000         0.920         0.063        0.080    55% kept      0.4
         25        432       5000         0.900         0.054        0.160      50% no      0.4
         30        430       5000         0.860         0.042        0.180      48% no      0.4
  30 iterations in 20.5 s
```

AlphaZero learns a good deal in 20 seconds but does not learn to play perfectly:

- The network alone goes from 55% of the positions, about what a random move gets (58%), to 85%.
- With the search, it never loses as the first player against minimax from the fifth iteration on,
  and wins every game it starts against a random player. As the second player it still loses 20
  games in 100 against minimax at the end, and 6 at its best, at iteration 15.
- The search with the network plays an optimal move in 97.4% of the positions, little more than
  plain MCTS with the same 50 simulations, 96.8% in \ref bitrl_example_mcts_tic_tac_toe. The
  network has not yet made the search better than random rollouts do.
- Its values are far from exact: a mean error of 0.57 over all positions, while its loss on the
  positions of its own games falls to 0.04. Self-play between two good players reaches few of the
  4,520 positions, those after a blunder hardly at all, and the network learns values only where it
  has seen positions. Its self-play games become mostly draws, the first player's mean outcome
  falling from 0.26 to under 0.2, as they should between good players.
- The gate keeps half the candidates until iteration 24 and none after it, so the best network,
  and with it the measures, do not change in the last six iterations.

The run is small, a few seconds of self-play per iteration. More games, more simulations, a longer
run, or the symmetries of the board are the usual next steps; this example keeps the settings it
was first run with.

## The code

\include alphazero_games/alphazero_games.cpp
