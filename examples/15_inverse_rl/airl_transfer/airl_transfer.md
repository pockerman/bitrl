\page bitrl_example_airl_transfer AIRL after the dynamics change: a maze whose wall has moved

AIRL (Fu, Luo and Levine, 2018) recovers a reward \f$g\f$ of the state that is meant to be free of
the dynamics it was learned in, because a second term, the shaping \f$h\f$, takes up the part that
depends on them. Its paper tests that by moving a wall of a maze after learning: a policy copied
from the expert walks into the wall, a policy trained again on \f$g\f$ finds the new way. This
example does the same on the grid of terrain of the other inverse RL examples, with a wall across
it whose gap moves from the left to the right.

![In the maze with its gap moved, the expert's own policy still heads for the old gap and stays at the wall; the best policy of AIRL's reward, planned in the new maze, goes to the new gap and on to the goal.](airl_transfer.gif)

## What you need

Nothing beyond bitrl. The discriminator is
\ref bitrl::rl::irl::AIRLDiscriminator "AIRLDiscriminator", the grid
\ref bitrl::envs::irl::FeatureGridWorld "FeatureGridWorld" with its walls, `#`, cells that cannot be
entered: a move into one leaves the agent where it is. A wall changes the dynamics and leaves the
reward of every other cell as it was.

## The set-up

@code
S.....gg..      S.....gg..
..ww..gg..      ..ww..gg..
..ww......      ..ww......
#.########      ########.#
..........      ..........
..gggg.ww.      ..gggg.ww.
..gggg.ww.      ..gggg.ww.
.........G      .........G
@endcode

The expert is the best policy of the true reward in the left maze, where road costs 0.05, grass
0.3, water 1 and the goal gives 1; a step slips one time in ten. It shows the way in 50
demonstrations, down through the gap on the left and along the road to the goal.

AIRL sees a cell as its four features, road, grass, water and goal, which \f$g\f$ reads, and where
it is, one-hot, which \f$h\f$ reads: the reward may depend only on the terrain, the value on where the
agent is. Its policy step is done exactly. With
\f$f(s, a, s') = g(s') + \gamma h(s') - h(s)\f$, the policy AIRL trains maximises \f$f\f$ plus its
entropy, and since the shaping does not change which policy is best, that is the soft-optimal
policy of \f$g\f$, which \ref bitrl::rl::irl::soft_value_iteration "soft_value_iteration" computes.
So every iteration takes that policy, samples 10 episodes of it in the left maze, and updates the
discriminator on them. In a problem without known dynamics PPO would take the policy step, as in
\ref bitrl_example_airl_warehouse; here the game is played without the noise of a learner.

## What it found

**The game** settles within 50 iterations: the discriminator gives the expert's steps and the
policy's about the same probability of being the expert's, near 0.5, and the best policy of
\f$g\f$ loses 0.050 of the true reward in the left maze. It stays there to the 300th iteration.

**The reward** is \f$g = (-2.37, -4.21, -3.99, +13.84)\f$ for road, grass, water and the goal,
against the true \f$(-0.05, -0.3, -1, +1)\f$. Its scale is AIRL's own; what matters for a policy is
the order and the ratios. The order is right except that grass and water cost about the same: the
expert never has to choose between them, so nothing tells them apart. Road is too dear, more than
half the cost of grass where it should be a sixth. \f$h\f$ follows the expert's value, with a
correlation of 0.70 over the open cells.

**After the change**, each reward is planned on in the right maze, with value iteration, and the
policies are taken over as they are:

| | left maze | gap moved |
| - | -: | -: |
| the true reward | 0 | 0 |
| AIRL's \f$g\f$ | 0.050 | 0.176 |
| maximum-entropy IRL | 0.050 | 0.176 |
| only the goal | 1.104 | 1.561 |
| the expert's policy, as it is | 0 | 1.429 |
| AIRL's policy, as it is | 0.458 | 1.296 |
| moving at random | 3.495 | 3.794 |

The expert's own policy, the best there is in the left maze, loses 1.43 once the gap has moved: it
heads for the old gap and stays at the wall. AIRL's soft policy does the same. \f$g\f$, planned on in
the new maze, finds the new gap and loses 0.18. That is not 0: with road so dear, its best policy
cuts across the grass at the top right where the true reward keeps to the road, as the GIF shows.
Two more seeds of AIRL give rewards within 0.2 of these and the same EVD.

Maximum-entropy IRL, fitted to the same demonstrations from their starts and with a prior, as in
\ref bitrl_example_max_entropy_irl, does exactly as well. Both recover a reward of the terrain from
the same visits, and both get grass and water wrong in the same way. What AIRL adds is that it does
not need the dynamics to learn the reward, only a learner that samples them; on this grid, where
the dynamics are known, it has no edge.

## Running the example

@code{.sh}
./airl_transfer [--demonstrations 50] [--iterations 300] [--seeds 3]
python examples/tools/feature_grid_gif.py feature_grid_shifted.txt \
    --demonstrations old_policy_shifted.csv --title "the expert's policy, as it is" \
    --demonstrations airl_shifted.csv --title "AIRL's reward, planned in the new maze" \
    --episodes 0 --out airl_transfer.gif
@endcode

It takes about 20 seconds, most of it in the three runs of AIRL.

## Output

@code
1. The maze the expert shows the way in, and the same maze with its gap moved
   S.....gg..      S.....gg..
   ..ww..gg..      ..ww..gg..
   ..ww......      ..ww......
   #.########      ########.#
   ..........      ..........
   ..gggg.ww.      ..gggg.ww.
   ..gggg.ww.      ..gggg.ww.
   .........G      .........G
   50 demonstrations of the expert, 17.8 steps on average

2. AIRL, seed 0: 300 iterations of 10 episodes of its policy
   iteration   D on the expert   D on the policy   EVD of the best policy of g
           0             0.823             0.811                        5.9383
          50             0.519             0.465                        0.0504
         100             0.515             0.512                        0.0504
         150             0.528             0.502                        0.0504
         200             0.491             0.477                        0.0504
         250             0.539             0.537                        0.0504
         299             0.523             0.506                        0.0504

3. What it recovered
                              road  grass  water   goal
   g, AIRL                   -2.37  -4.21  -3.99 +13.84
   the true reward           -0.05  -0.30  -1.00  +1.00
   correlation of h with the expert's values, over the open cells: 0.70

4. After the change: the EVD of each reward's best policy, planned in each maze, and of the policies as they are
                                                its maze    gap moved
   the true reward                                0.0000       0.0000
   AIRL's g                                       0.0504       0.1763
   maximum-entropy IRL                            0.0504       0.1763
   only the goal                                  1.1035       1.5614
   the expert's policy, as it is                  0.0000       1.4289
   AIRL's policy, as it is                        0.4576       1.2958
   moving at random                               3.4947       3.7940

   AIRL from other seeds
   seed     road  grass  water   goal    corr(h)     its maze    gap moved
      1    -2.38  -4.03  -3.90 +13.95       0.71       0.0504       0.1763
      2    -2.40  -4.28  -3.85 +14.16       0.69       0.0504       0.1763

   wrote old_policy_shifted.csv, airl_shifted.csv and feature_grid_shifted.txt in 20 s
@endcode

## The code

\include airl_transfer/airl_transfer.cpp
