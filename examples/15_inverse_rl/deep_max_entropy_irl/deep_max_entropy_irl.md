\page bitrl_example_deep_max_entropy_irl Deep maximum-entropy IRL: a reward a weighted sum cannot express

Maximum-entropy IRL in \ref bitrl_example_max_entropy_irl recovers a reward that is a weighted sum
of the features of a cell. Many rewards are not. Deep maximum-entropy IRL (Wulfmeier, Ondruska and
Posner, 2015) keeps the same model of the expert and the same gradient, but makes the reward a
neural network of the features. This example gives the grid a reward that no weighted sum of its
features can express, and compares the two.

![On a grid the expert never saw: the best policy of the true reward keeps to the road along the lakes; that of the deep reward cuts across one cell of water; that of the linear reward goes down the grass at the edge, through a marsh.](deep_max_entropy_irl.gif)

## What you need

bitrl built with libtorch, which it is by default. The method is
\ref bitrl::rl::irl::DeepMaxEntIRL "DeepMaxEntIRL", on the grid of
\ref bitrl_example_expert_demonstrations with another map and another reward.

## Marshes

Grass next to water is a marsh, and entering it costs as much as entering the water. Grass
elsewhere is dry and cheap, and a road next to water is as good as any road:

| cell           | reward |
| -------------- | -----: |
| road           |  -0.05 |
| road by water  |  -0.05 |
| dry grass      |  -0.10 |
| marsh          |  -1.00 |
| water          |  -1.00 |
| goal           |  +1.00 |

The features of a cell are its terrain, one of road, grass, water and the goal, and whether it is
next to water. Being next to water is bad on grass and harmless on a road, so no weight for "next
to water" fits both, and no weighted sum of the features gives this reward. A network of the
features can.

The training grid has roads along its lakes, dry grass to cut corners and marshes to avoid. Of the
expert's 648 steps in 50 demonstrations, 22.5% are on roads by the water and 53.7% on dry grass,
and only 0.5% in a marsh and 0.3% in the water, both by slipping.

## The method

The expert is modelled as in \ref bitrl_example_max_entropy_irl, by the soft policy of the reward
\f$R_\theta(s') = f_\theta(\phi(s'))\f$, and the steps ascend the same objective,
\f$g = \sum_s D_E(s) R_\theta(s) - \mathbb{E}_{s_0}[V_\theta(s_0)]\f$. Its gradient with respect to
the reward of each state is the expert's discounted visits to it less those of the soft policy,

\f[
\frac{\partial g}{\partial R_\theta(s)} = D_E(s) - D_\theta(s),
\f]

and back-propagation carries it to the weights of the network: each step is one soft value
iteration, one \ref bitrl::rl::irl::expected_visits "expected_visits", and one step of Adam on the
loss \f$-\sum_s (D_E(s) - D_\theta(s)) R_\theta(s)\f$, with the visits held fixed.

@code{.cpp}
DeepMaxEntIRLConfig config;
config.hidden = {32, 32};
config.gamma = 0.95;
config.max_iterations = 300;
config.horizon = env.max_steps();
DeepMaxEntIRL deep(features.cols(), config);

const auto result = deep.fit(env, features, env.start_distribution(), demos);
const auto rewards_elsewhere = deep.rewards(features_of(new_grid));
@endcode

`rewards()` gives the reward of any matrix of features, a cell a row, so the network can be taken
to another grid. With `config.hidden = {}` the network is linear, and the method is
\ref bitrl::rl::irl::MaxEntIRL "MaxEntIRL" with Adam in place of plain gradient ascent. That is
the linear method this example compares with: the same features, optimiser, steps and seed.

## What they found

Deep IRL climbs much faster. After 50 steps its objective is 7.1, against -22.2 for the linear
reward, which takes all 300 steps to reach -2.2. At the end, the best policy of the deep reward
loses 0.175 of the true reward on the training grid, and that of the linear reward 0.273.

Neither converges, and the deep objective climbs past 0 and keeps climbing. That is the data again.
The demonstrations reach the goal sooner than any policy can on average: their discounted count of
the goal is 0.551, and no policy's is more than 0.524. No reward makes a soft policy match visits
that no policy reaches, so the objective has no maximum, and the rewards grow without bound, the
goal's fastest. The network, free to fit the visits to every kind of cell, follows this further
than the linear reward does. Its log-likelihood of the demonstrations, which is not what the steps
ascend on a grid that slips, peaks at -1.2 near step 50 and falls to -4.6.

The rewards each found, by kind of cell and shifted so that a road is 0, are in section 3 of the
output. Their scale is meaningless, since it keeps growing, and so is much of their detail: only
the differences that change which way the best policy goes matter. The linear reward shows the
limitation it has to have: it makes "next to water" cost 0.87 on a road, where it should cost
nothing, and dry grass *better* than a road. The deep reward has the goal far above everything
else, and it makes a road by the water cost about as much as a marsh and the water.

## A grid the expert never saw

The new grid has two lakes, a road along the edge of each, marshes round them, and dry grass. The
best policy of the true reward follows the roads along the water.

| reward             | its grid | new grid |
| ------------------ | -------: | -------: |
| the true reward    |   0.0000 |   0.0000 |
| deep               |   0.1748 |   0.2793 |
| linear             |   0.2731 |   0.5423 |
| moving at random   |   7.7156 |   4.2198 |

The deep reward transfers with half the loss of the linear one. The GIF shows where both go wrong
from the top start. The best policy of the linear reward goes down the grass on the left-hand
edge, through a marsh beside the lower lake, because its reward makes dry grass better than a road
and charges every road by the water. That of the deep reward takes the road down and crosses the
lower lake, one cell of water, instead of going round. Its reward charges water no
more than a road by the water, because the expert entered water in only 0.3% of its steps, all by
slipping, and the demonstrations say little more about water than that it is rare. As in
\ref bitrl_example_max_entropy_irl, a reward is recovered only as far as the demonstrations
exercise it, however flexible the model of it.

## Running the example

@code{.sh}
./deep_max_entropy_irl [--demonstrations 50] [--iterations 300]
python examples/tools/feature_grid_gif.py feature_grid_marsh.txt \
    --demonstrations expert_marsh.csv --title "the true reward" \
    --demonstrations deep_marsh.csv --title "deep maximum-entropy IRL" \
    --demonstrations linear_marsh.csv --title "linear maximum-entropy IRL" \
    --episodes 1,2 --out deep_max_entropy_irl.gif
@endcode

It takes about a second: 300 steps of each method, each a soft value iteration on 80 cells and a
pass of the network over them.

## Output

@code
1. The true reward of entering a cell, and the expert's 50 demonstrations
                   reward     share of steps
   road             -0.05              15.3%
   road by water    -0.05              22.5%
   dry grass        -0.10              53.7%
   marsh            -1.00               0.5%
   water            -1.00               0.3%
   goal             +1.00               7.7%
   648 steps, 13.0 an episode
   discounted visits to the goal: 0.5507 in the demonstrations, at most 0.5244 for any policy

2. Deep (two layers of 32) and linear maximum-entropy IRL, Adam, from the same start
     step      objective g      log-likelihood
              deep   linear      deep   linear
        0  -26.541  -33.229   -26.409  -33.320
        1  -24.285  -32.777   -24.262  -32.859
        2  -22.053  -32.341   -21.989  -32.413
       50    7.142  -22.217    -1.218  -22.183
      100   14.641  -13.752    -1.693  -13.908
      150   22.406   -7.085    -2.768   -7.573
      200   28.606   -4.460    -3.681   -5.283
      250   39.166   -3.126    -3.792   -4.197
      300   48.151   -2.242    -4.601   -3.522
   the gradient, the expert's visits less the policy's: deep 0.448, linear 1.070

3. The reward of each kind of cell, shifted so that a road is 0
                      true     deep   linear
   road              +0.00    +0.00    +0.00
   road by water     +0.00   -35.80    -0.87
   dry grass         -0.05   -26.08    +0.26
   marsh             -0.95   -36.31    -0.61
   water             -0.95   -36.33    -1.38
   goal              +1.05  +110.37   +17.63

4. The EVD of the best policy of each reward
                              its grid   new grid
   the true reward              0.0000     0.0000
   deep                         0.1748     0.2793
   linear                       0.2731     0.5423
   moving at random             7.7156     4.2198

   wrote expert_marsh.csv, deep_marsh.csv, linear_marsh.csv and feature_grid_marsh.txt
@endcode

The EVD is in the discounted return of the true reward, from the dynamics.
