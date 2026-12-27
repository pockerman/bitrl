\page bitrl_example_mcts_tic_tac_toe Monte Carlo tree search on tic-tac-toe, against a perfect player

AlphaZero chooses its moves with Monte Carlo tree search and the PUCT rule, with priors and values
from a network. This example runs the same search without a network, in two ways: with uniform
priors and a random game to the end to value each new position, which is plain Monte Carlo tree
search, and with uniform priors and the exact values of minimax, the best a value network could
ever learn. It measures both against the perfect player of \ref bitrl_example_minimax_games as the
number of simulations per move grows.

## What you need

Nothing beyond bitrl. The
<a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_alphazero_guide.html">AlphaZero guide</a>
explains the search.

## The search

\ref bitrl::rl::games::PUCTSearch "PUCTSearch" builds a tree from the position to move in, one
path a simulation. At each node it takes the move that maximises

\f[
Q(s, a) + c_{\text{puct}}\, P(s, a)\, \frac{\sqrt{N(s)}}{1 + N(s, a)},
\f]

the mean value of the move so far plus a bonus that is large for a move with a high prior
\f$P\f$ and few visits \f$N(s, a)\f$. A position new to the tree is valued once, by an evaluator
(\ref bitrl::rl::games::game_evaluator "game_evaluator") that gives the priors of its moves and its
value for the player to move; the value is added along the path, negated at every ply. After the
simulations, \ref bitrl::rl::games::PUCTPlayer "PUCTPlayer" plays the most visited move.
\ref bitrl::rl::games::RolloutEvaluator "RolloutEvaluator" gives uniform priors and the outcome of
random games, which makes the search plain MCTS; the example's `ExactEvaluator` gives uniform priors
and the value of \ref bitrl::rl::games::Minimax "Minimax". \f$c_{\text{puct}} = 1.5\f$, without
root noise, which is only for self-play.

## Run it

```
./mcts_tic_tac_toe [--max-simulations 1600] [--games 100] [--positions 0]
```

`--positions` checks only that many positions, drawn at random; 0 checks all of them. The whole run
takes about 4.4 s.

## What it shows

For each number of simulations: the share of the 4,520 positions where the game goes on in which the
search plays a move that minimax says is optimal (a random move is optimal in 58.0% of them, on
average), the games it lost out of 100 against the perfect player, moving first and second, and the
games it won and lost against a random player.

```
Plain MCTS: uniform priors, one random rollout a leaf
  simulations  optimal moves  vs minimax first  vs minimax second  vs random first  vs random second  ms a move
                              (lost)            (lost)             (won / lost)     (won / lost)
            2          58.7%              100%               100%      76% /  16%       43% /  54%      0.001
            5          75.7%               79%                93%      89% /   7%       59% /  31%      0.002
           10          87.9%               56%                92%      94% /   4%       68% /  18%      0.003
           25          94.9%               22%                79%      93% /   3%       84% /   2%      0.004
           50          96.8%                4%                71%      98% /   0%       78% /   5%      0.007
          100          98.4%                1%                58%     100% /   0%       84% /   5%      0.011
          200          99.2%                0%                30%      98% /   0%       89% /   3%      0.018
          400          99.8%                0%                21%      99% /   0%       90% /   0%      0.030
          800          99.9%                0%                17%      99% /   0%       85% /   1%      0.057
         1600         100.0%                0%                 5%      98% /   0%       87% /   0%      0.105

Uniform priors, exact values from minimax
  simulations  optimal moves  vs minimax first  vs minimax second  vs random first  vs random second  ms a move
                              (lost)            (lost)             (won / lost)     (won / lost)
            2          58.7%              100%               100%      76% /  16%       43% /  54%      0.001
            5          88.3%               75%                90%      87% /   8%       63% /  24%      0.001
           10         100.0%                0%                 0%      95% /   0%       82% /   0%      0.002
           25         100.0%                0%                 0%     100% /   0%       88% /   0%      0.003
           50         100.0%                0%                 0%     100% /   0%       84% /   0%      0.005
          100         100.0%                0%                 0%      99% /   0%       86% /   0%      0.009
          200         100.0%                0%                 0%      98% /   0%       92% /   0%      0.016
          400         100.0%                0%                 0%     100% /   0%       98% /   0%      0.029
          800         100.0%                0%                 0%      98% /   0%       92% /   0%      0.054
         1600         100.0%                0%                 0%      99% /   0%       95% /   0%      0.099
```

With two simulations the search sees a single move, and plays about as well as a random player.
Plain MCTS then improves steadily: it stops losing as the first player from about 200 simulations,
and with 1600 it plays an optimal move in all but a handful of the 4,520 positions. As the second
player it still loses 5 games in 100 at 1600 simulations. The two measures weigh mistakes
differently: a position counts once among 4,520, however often games reach it, while the perfect
player steers every game through a few positions where only one move does not lose. A mistake there,
made now and then because the random games give noisy values, costs a game every time. A share of
positions can therefore look perfect while the games are not, which is why the AlphaZero examples
measure both.

With exact values, ten simulations, about one visit to every move, are enough for perfect play: the
search only has to compare the values of the moves. Everything that plain MCTS spends its
simulations on beyond that makes up for its noisy values. That is the room a value network has: the
closer it comes to the exact values, the fewer simulations the search needs.

## The code

\include mcts_tic_tac_toe/mcts_tic_tac_toe.cpp
