\page bitrl_example_ranked_demonstrations Learning a reward from rankings: T-REX and D-REX

Every method of the earlier examples copies an expert and can at best do as well as it. T-REX
(Brown, Goo, Nagarajan and Niekum, 2019) learns from demonstrations that are all imperfect, ranked
from worse to better: a reward that explains the ranking says what improves from one
demonstration to the next, and its best policy can do better than the best of them. D-REX (Brown,
Goo and Niekum, 2019) makes the ranking itself, by adding more and more noise to a clone of the
demonstrations. This example runs both on the grid of terrain of the other inverse RL examples.

![The best demonstrator wades through the water; the best policy of T-REX's reward paces the top road and never reaches the goal; the best policy of D-REX's reward goes round the water to the goal.](ranked_demonstrations.gif)

## What you need

Nothing beyond bitrl. The reward is
\ref bitrl::rl::irl::PreferenceReward "PreferenceReward", fitted to comparisons drawn by
\ref bitrl::rl::irl::ranked_pairs "ranked_pairs"; D-REX's episodes come from
\ref bitrl::rl::irl::noisy_demonstrations "noisy_demonstrations" and the clone from
\ref bitrl::rl::irl::TabularBehaviourCloning "TabularBehaviourCloning".

## The method

The reward model is that of Bradley and Terry: segment \f$\sigma^1\f$ is preferred to
\f$\sigma^2\f$ with probability

\f[
P(\sigma^1 \succ \sigma^2) = \frac{e^{\sum_{s \in \sigma^1} r_\theta(s)}}
    {e^{\sum_{s \in \sigma^1} r_\theta(s)} + e^{\sum_{s \in \sigma^2} r_\theta(s)}},
\f]

and \f$\theta\f$ minimises the cross-entropy against the labels. Here \f$r_\theta\f$ is linear in a
cell's four features, road, grass, water and goal, and a segment is the cells its steps entered.
T-REX draws two demonstrations of different ranks and a segment of up to 20 steps of each, the
better one's starting no earlier, in proportion, so that it shows at least as much progress; the
better segment is the preferred one.

A segment that reaches the goal stops there and is shorter. Between segments of the same length a
constant added to the reward cancels, and nothing could tell whether ending the episode is worth
more than going on. On this grid that constant decides everything: a reward that is positive on the
road makes wandering on the road better than finishing.

## The demonstrators

Five demonstrators, the expert of the other examples with each action replaced by a random one with
probability \f$\epsilon\f$ = 1, 0.8, 0.6, 0.4 and 0.2, five episodes each. Even the best, at 0.2, is
worth \f$-0.92\f$ against the expert's \f$-0.41\f$: it loses 0.51 of the true reward.

## What it found

**T-REX**, given the demonstrators' ranking, orders 81% of fresh comparisons right. Its reward is
\f$(+0.068, -0.315, -0.160, +1.631)\f$ for road, grass, water and goal. Grass is bad and the goal good,
as they should be, but water costs half what grass does, and road is *positive*. The demonstrators
differ mostly by how much they wander at random, not by which terrain they cross, so the ranking
says little about water against grass. And the positive road is fatal: discounted by 0.95, staying
on the road for ever is worth \f$0.068 / 0.05 = 1.36\f$, nearly the goal's 1.63, so the best policy
of this reward paces the top road and does not go to the goal at all. It loses 0.59, a little more
than the best demonstrator.

**D-REX** clones the best demonstrator's five episodes and ranks the clone's episodes by the noise
added to them, \f$\epsilon\f$ = 1, 0.75, 0.5, 0.25 and 0.02. Its reward,
\f$(-0.008, -0.290, -0.304, +2.663)\f$, has the road near zero, grass and water about equally bad and
the goal clearly best. Its best policy loses 0.026: it does far better than every demonstration it
learned from, the best demonstrator's 0.51 and the clone's 1.15, and keeps to the road round the
water where the best demonstrator wades through.

**Against the alternatives**:

| | its value | EVD | EVD, new grid |
| - | -: | -: | -: |
| the true reward | \f$-0.413\f$ | 0 | 0 |
| T-REX | \f$-1.002\f$ | 0.589 | 0.514 |
| D-REX | \f$-0.439\f$ | 0.026 | 0.025 |
| maximum-entropy IRL, from the best demonstrator | \f$-0.628\f$ | 0.215 | 1.652 |
| the clone of the best demonstrator | \f$-1.558\f$ | 1.145 | - |
| the best demonstrator | \f$-0.922\f$ | 0.509 | - |

Maximum-entropy IRL, fitted to the best demonstrator's episodes as if they were an expert's, does
better than the demonstrator on its own grid and badly on the grid none of them saw, where D-REX's
reward still loses only 0.025.

These are one draw of the demonstrations and of the comparisons; other draws were not run. T-REX
and D-REX fit the same model, so what separates them here is the episodes each was given and the
constant each ended with.

## Running the example

@code{.sh}
./ranked_demonstrations [--episodes 5] [--pairs 1000] [--epochs 50]
python examples/tools/feature_grid_gif.py feature_grid_map.txt \
    --demonstrations best_demonstrator.csv --title "the best demonstrator" \
    --demonstrations trex_policy.csv --title "T-REX's reward" \
    --demonstrations drex_policy.csv --title "D-REX's reward" \
    --episodes 0,1 --out ranked_demonstrations.gif
@endcode

It takes about 8 seconds, most of it fitting the two rewards.

## Output

@code
1. Five demonstrators: the expert, with each action replaced by a random one with probability epsilon, 5 episodes each
    epsilon    its value   its episodes' reward
        1.0      -4.2004               -66.7300
        0.8      -3.4453               -29.3200
        0.6      -2.5489                -8.9500
        0.4      -1.6388                -4.8200
        0.2      -0.9220                -2.4400
   the expert itself, with no noise: -0.4131

2. T-REX: the demonstrations ranked by their demonstrator
   T-REX: 1000 comparisons of segments of up to 20 steps; loss 0.909 after the first epoch, 0.409 after the last;
   it orders 83% of them and 81% of 500 fresh ones right
                                         road   grass   water    goal
   the reward T-REX recovered          +0.068  -0.315  -0.160  +1.631
   the true reward                     -0.050  -0.300  -1.000  +1.000

3. D-REX: no ranking given; the best demonstrator's 5 episodes cloned, and the clone's episodes ranked by the noise added
   D-REX: 1000 comparisons of segments of up to 20 steps; loss 0.952 after the first epoch, 0.415 after the last;
   it orders 80% of them and 83% of 500 fresh ones right
                                         road   grass   water    goal
   the reward D-REX recovered          -0.008  -0.290  -0.304  +2.663

4. The best policy of each reward, scored by the true reward
                                       its value          EVD EVD, new grid
   the true reward                       -0.4131       0.0000       0.0000
   T-REX                                 -1.0020       0.5889       0.5137
   D-REX                                 -0.4386       0.0255       0.0247
   maximum-entropy IRL, the best one's    -0.6276       0.2145       1.6517
   the clone of the best one, as it is    -1.5583       1.1452            -
   the best demonstrator                 -0.9220       0.5089            -

   wrote best_demonstrator.csv, trex_policy.csv, drex_policy.csv and feature_grid_map.txt in 7 s
@endcode

## The code

\include ranked_demonstrations/ranked_demonstrations.cpp
