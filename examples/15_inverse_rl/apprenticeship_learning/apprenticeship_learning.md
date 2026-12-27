\page bitrl_example_apprenticeship_learning Apprenticeship learning: matching the expert's features

Behaviour cloning copies the expert's actions, and has nothing to say where the expert never went.
Apprenticeship learning (Abbeel and Ng, 2004) copies something else: how much of each feature the
expert collects. It looks for a policy whose *feature expectations* match the expert's, and such a
policy does as well as the expert under every reward linear in those features, the unknown true one
included. It finds that policy by solving the environment for a reward at every step, so the policy
it gives is defined in every state, and acts sensibly where the demonstrations never went.

![From starts the expert never used: the policy apprenticeship learning found heads for the goal by the road and one cell of water; a behaviour cloning table of the same demonstrations wanders through the water and the grass.](apprenticeship_learning.gif)

## What you need

Nothing beyond bitrl. The method is
\ref bitrl::rl::irl::ApprenticeshipLearning "ApprenticeshipLearning", on the grid of
\ref bitrl_example_expert_demonstrations, with the feature expectations of a policy from
\ref bitrl::rl::irl::expected_visits "expected_visits".

## Feature expectations

The reward of the grid is linear in the four features of the cell entered, road, grass, water and
the goal: \f$R(s') = w^\top \phi(s')\f$. The discounted return of a policy is then a dot product,

\f[
\mathbb{E}\left[\sum_t \gamma^t R(s_{t+1})\right] = w^\top \mu(\pi),
\qquad
\mu(\pi) = \mathbb{E}\left[\sum_t \gamma^t \phi(s_{t+1})\right],
\f]

and a policy with the expert's \f$\mu\f$ collects the expert's return whatever \f$w\f$ is. The
expert's \f$\hat\mu_E\f$ is estimated from the demonstrations with
\ref bitrl::rl::irl::feature_expectations "feature_expectations". A candidate policy's \f$\mu\f$ is
computed exactly from the known dynamics: \ref bitrl::rl::irl::expected_visits "expected_visits"
pushes the start distribution through the policy step by step and sums the discounted visits to
every cell, and the visits times the features are \f$\mu\f$.

## The projection method

Each iteration asks: in which direction do the policies found so far fall furthest short of the
expert? That direction, \f$w_i = \hat\mu_E - \bar\mu_{i-1}\f$, is used as a reward, and value
iteration finds the best policy for it. Its feature expectations \f$\mu_i\f$ go into the mixture:
\f$\hat\mu_E\f$ is projected on the line from \f$\bar\mu_{i-1}\f$ to \f$\mu_i\f$, which gives
\f$\bar\mu_i\f$, a mixture of the policies found. The *margin*
\f$\lVert \hat\mu_E - \bar\mu_i \rVert_2\f$ never grows, and bounds how much worse than the expert
the mixture can do under any reward with \f$\lVert w \rVert_2 \le 1\f$.

@code{.cpp}
ApprenticeshipLearningConfig config;
config.gamma = 0.95;
config.epsilon = 0.01;
config.horizon = env.max_steps();
const ApprenticeshipLearning learner(config);

const auto mu_expert = feature_expectations(demos, env.features(), config.gamma);
const auto result = learner.fit(env, env.features(), env.start_distribution(), mu_expert,
                                uniform_policy(env.n_states(), env.n_actions()));
const auto best = result.policies[result.closest(mu_expert)];
@endcode

The mixture is played by drawing one of its policies, with the probabilities in `result.mixture`,
at the start of every episode. `result.closest()` gives the single policy whose feature
expectations are nearest the expert's, which is usually what one wants.

## What it found

From a policy that moves at random, worth -4.2 by the true reward, the margin falls quickly, from
6.9 to 0.7 in three policies, and then slowly. It never reaches the 0.01 asked for: it stops at
0.33. The reason is the estimate it is matching. Fifty demonstrations estimate the expert's feature
expectations to within 0.81 of the exact ones, mostly through which of the two starts each episode
happened to draw, and a policy that matched the estimate exactly would be matching that noise.

Even so, the closest policy is worth -0.538 by the true reward, against the expert's -0.413. With
2000 demonstrations the estimate is within 0.019 and the closest policy is worth -0.414, the
expert's value to three decimals.

The weights are not the reward. The last \f$w\f$, scaled to unit length, is
\f$(-0.57, -0.58, -0.57, +0.09)\f$ for road, grass, water and the goal, and the true one
\f$(-0.03, -0.21, -0.69, +0.69)\f$: the cosine between them is 0.59. Each \f$w_i\f$ is the direction
in which the policies found so far fall short, which is what the method needs, not an estimate of
what the expert wants. Recovering the reward is the job of the next examples.

## Where the expert never went

The policy apprenticeship learning finds is the best policy of a reward, so it has an action in
every cell. From the two starts the expert never used, it is worth -0.421, against the expert's
-0.299, and a behaviour cloning table of the same 50 demonstrations, which acts at random in cells
it never saw, is worth -1.829. In the GIF, the left-hand policy goes straight for the goal,
crossing one cell of water the expert would have gone round; the clone wanders through the lake
and the grass before it finds cells it knows.

## Running the example

@code{.sh}
./apprenticeship_learning [--demonstrations 50] [--iterations 30]
python examples/tools/feature_grid_gif.py feature_grid_new_starts.txt \
    --demonstrations apprenticeship_new_starts.csv --title "apprenticeship learning, closest policy" \
    --demonstrations clone_new_starts.csv --title "behaviour cloning, same demonstrations" \
    --episodes 6,2,0 --out apprenticeship_learning.gif
@endcode

It takes less than half a second: 30 rounds of value iteration on 80 cells.

## Output

@code
1. The expert's feature expectations, discount 0.95
                                         road   grass   water    goal
   from 50 demonstrations               7.651   1.289   0.112   0.547
   of its policy, from the dynamics     8.455   1.188   0.145   0.511
   the demonstrations estimate them to within 0.812

2. The projection method, from a policy that moves at random
   policy   margin   weights of its reward (unit length)    true value
                       road  grass  water   goal
        0    6.858   (moves at random)                 -4.200
        1    3.228    -0.56  -0.79  -0.22  +0.08       -3.072
        2    2.651    +0.32  -0.61  -0.72  +0.05       -1.002
        3    0.705    -0.28  -0.58  -0.76  +0.08       -0.428
        4    0.617    -0.99  +0.11  -0.07  +0.05       -6.279
        5    0.575    -0.92  -0.38  -0.11  +0.07      -10.752
        6    0.559    -0.76  -0.49  -0.42  +0.08       -4.546
        7    0.557    -0.59  -0.60  -0.54  +0.09       -3.114
        8    0.427    -0.52  -0.62  -0.59  +0.09       -0.515
        9    0.384    -0.92  -0.12  -0.36  +0.07       -3.984
       10    0.379    -0.72  -0.51  -0.46  +0.08       -4.346
       11    0.378    -0.60  -0.58  -0.54  +0.09       -3.328
       12    0.377    -0.56  -0.60  -0.57  +0.09       -1.300
       13    0.364    -0.50  -0.60  -0.62  +0.09       -0.512
       14    0.360    -0.70  -0.45  -0.55  +0.08       -2.920
       15    0.360    -0.60  -0.55  -0.58  +0.09       -1.938
       16    0.359    -0.57  -0.58  -0.58  +0.09       -0.914
       17    0.352    -0.52  -0.62  -0.59  +0.09       -0.515
       18    0.349    -0.67  -0.49  -0.55  +0.09       -1.938
       19    0.349    -0.57  -0.59  -0.57  +0.09       -1.937
       20    0.339    -0.54  -0.59  -0.59  +0.09       -0.538
       21    0.335    -0.72  -0.46  -0.51  +0.08       -2.979
       22    0.335    -0.61  -0.57  -0.54  +0.09       -3.328
       23    0.334    -0.57  -0.59  -0.57  +0.09       -1.572
       24    0.330    -0.54  -0.59  -0.59  +0.09       -0.538
       25    0.328    -0.67  -0.50  -0.54  +0.09       -1.938
       26    0.328    -0.58  -0.59  -0.56  +0.09       -2.015
       27    0.328    -0.55  -0.59  -0.58  +0.09       -1.174
       28    0.326    -0.53  -0.59  -0.60  +0.09       -0.501
       29    0.326    -0.61  -0.55  -0.57  +0.09       -1.938
       30    0.326    -0.57  -0.58  -0.57  +0.09       -1.898
   stopped after 31 policies

3. What it found, by the true reward
   the expert                                -0.413
   the mixture of 28 policies                -0.617
   the closest policy, 20                    -0.538
   moving at random                          -4.200
   the last weights:  -0.57  -0.58  -0.57  +0.09; the true ones:  -0.03  -0.21  -0.69  +0.69
   cosine between them 0.59: the weights point where the policies fall short, they are not the reward

4. From starts the expert never used
   the expert                                -0.299
   the closest policy of apprenticeship      -0.421
   behaviour cloning of the same demos       -1.829

   wrote apprenticeship_new_starts.csv, clone_new_starts.csv and feature_grid_new_starts.txt
@endcode

The true value of a policy is its discounted return under the true reward, from the dynamics.

## The code

\include apprenticeship_learning/apprenticeship_learning.cpp
