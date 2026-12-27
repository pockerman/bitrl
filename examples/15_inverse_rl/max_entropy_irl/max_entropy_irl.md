\page bitrl_example_max_entropy_irl Maximum-entropy IRL: the expert's reward, and a grid it never saw

Apprenticeship learning finds a policy that does as well as the expert, but its weights are not the
expert's reward. Maximum-entropy inverse RL (Ziebart et al., 2008) recovers a reward. It models
the expert as *noisily rational*, taking better actions more often but every action sometimes, and
asks for the reward under which the demonstrations are most likely. A reward, unlike a policy, can
be taken to another environment with the same features: here, a grid the expert never saw.

![On a grid the expert never saw: the best policy of the true reward keeps to the road round the lake; the best policies of the reward maximum-entropy IRL recovered, and of the last weights of apprenticeship learning, wade straight through the water.](max_entropy_irl.gif)

## What you need

Nothing beyond bitrl. The method is \ref bitrl::rl::irl::MaxEntIRL "MaxEntIRL", on the grid of
\ref bitrl_example_expert_demonstrations, with
\ref bitrl::rl::irl::soft_value_iteration "soft_value_iteration" for the expert model and
\ref bitrl::rl::irl::expected_value_difference "expected_value_difference" to score what it finds.

## The model of the expert

For weights \f$w\f$ and the reward \f$R_w(s') = w^\top \phi(s')\f$ of the cell entered, soft value
iteration replaces the maximum of value iteration by its soft version, the log of the sum of the
exponentials:

\f[
Q_w(s, a) = \sum_{s'} P(s' \mid s, a) \left[ R_w(s') + \gamma V_w(s') \right],
\qquad
V_w(s) = \log \sum_a e^{Q_w(s, a)},
\qquad
\pi_w(a \mid s) = e^{Q_w(s, a) - V_w(s)}.
\f]

Of all the policies that collect the same features as the expert, \f$\pi_w\f$ is the one that
commits to nothing more: it has the largest causal entropy. The scale of \f$w\f$ is how sure the
expert is: twice the weights, and the better actions are taken far more often.

One consequence matters on this grid. Every step that does not end the episode earns the entropy of
its choice, up to \f$\log 4\f$, as a bonus on top of the reward. With weights of 0 the soft policy
is not uniform: it steers *away* from the goal, because reaching it stops the bonus. A recovered
reward has to outweigh that bonus to make the goal attractive.

## Fitting the reward

The weights are fitted by gradient ascent on the dual of the problem of maximum entropy,

\f[
g(w) = w^\top \hat\mu_E - \mathbb{E}_{s_0}\left[V_w(s_0)\right],
\qquad
\nabla_w g = \hat\mu_E - \mu(\pi_w),
\f]

which is concave in \f$w\f$. Its gradient is the expert's feature expectations less those of the
soft policy, which
\ref bitrl::rl::irl::expected_visits "expected_visits" computes exactly from the dynamics. Each
step of \ref bitrl::rl::irl::MaxEntIRL "MaxEntIRL" is one soft value iteration, one
`expected_visits` and one step of gradient ascent. At the optimum the feature expectations match,
as in apprenticeship learning, but the result is now a single reward.

When the dynamics are deterministic, \f$g\f$ is the discounted log-likelihood of the
demonstrations, \f$\frac{1}{m} \sum_i \sum_t \gamma^t \log \pi_w(a^i_t \mid s^i_t)\f$. On this
grid, where a step slips one time in ten, it is that likelihood with every next state averaged over
the dynamics, and the example prints the likelihood itself, as a diagnostic.

@code{.cpp}
MaxEntIRLConfig config;
config.gamma = 0.95;
config.learning_rate = 0.1;
config.max_iterations = 200;
config.horizon = env.max_steps();
const MaxEntIRL maxent(config);

const auto result = maxent.fit(env, env.features(), env.start_distribution(), demos);
const auto policy = optimal_policy(env, result.rewards, config.gamma);
@endcode

## Scoring a reward: the expected value difference

Recovered weights are hard to compare with the true ones: any multiple of a reward makes the same
policy best. The expected value difference (EVD) scores a reward by what it is for. Take the best
policy of the recovered reward, and ask how much less than the best policy it collects of the
*true* reward. It is 0 when the recovered reward leads to the right behaviour, however different it
looks.

## What it found

Gradient ascent from weights of 0 raises the log-likelihood of the 50 demonstrations from -27.2 to
-0.77 in 200 steps. The EVD of the best policy of the reward found falls to 0.086 within 25 steps,
and ends at 0.099: on its own grid the recovered reward is nearly as good as the true one. (At step
0 every policy is best for a reward of 0, and the one value iteration picks happens to do fairly
well.)

It does not converge: the gradient is still 0.37 after 200 steps, and the weights are still
growing, to 10.8 times the length of the true ones. That is the data, not the optimiser. The 50
demonstrations reach the goal sooner than any policy can on average: their discounted count of the
goal is 0.547, and no policy's is more than 0.524, because 32 of them drew the start nearer the goal
instead of the 25 expected. No reward makes a soft policy match counts that no policy reaches, so
\f$g\f$ has no maximum and keeps rising as the weights grow. A deterministic expert pushes the same
way, since a soft policy only becomes deterministic as its weights go to infinity.

The recovered reward is \f$(-7.24, -9.77, -9.76, +1.34)\f$ for road, grass, water and the goal.
Its direction has a cosine of 0.64 with the true weights, a little better than the 0.59 of the last
weights of apprenticeship learning. It has the order of road and grass right, but two things stand
out:

- Every step costs a lot, even on the road. That cost pays for the entropy bonus: without it the
  soft policy would wander rather than finish.
- Grass and water cost the same. The expert enters water only 0.11 times an episode, when it slips,
  so the demonstrations say little about water beyond "rare", and grass and water weighted alike
  match the counts.

## A grid the expert never saw

The new grid has the same terrain in another layout: the goal in the top right-hand corner, a lake
in front of it, a road round the lake. A reward that is right should keep the agent out of the
lake. The table scores the best policy of each reward on both grids.

| reward                         | its grid | new grid |
| ------------------------------ | -------: | -------: |
| the true reward                |   0.0000 |   0.0000 |
| maximum-entropy IRL            |   0.0994 |   1.3439 |
| apprenticeship learning, last  |   1.4846 |   1.6709 |
| only the goal                  |   1.0550 |   1.8114 |
| moving at random (no reward)   |   3.7873 |   4.5703 |

On the new grid the recovered reward does better than the alternatives, but far from the true one:
its EVD is 1.34. The GIF shows why. With grass and water costing the same, the shortest way to the
goal is through the lake, and its best policy takes it, where the true reward goes round on the
road. On the old grid the same reward lost only 0.099.

More demonstrations do not fix it. Refitted on 5, 50 and 500 fresh demonstrations, the EVD on the
new grid is 1.34, 1.15 and 1.24, and the cosine 0.66, 0.66 and 0.64. (The 50 of this table are a
different draw from the 50 above, which shows how much one draw matters.) More of the same
demonstrations only repeat what the expert already showed; they never show it choosing between
grass and water. That is the limit of recovering a reward from behaviour. A reward is identified
only as far as the demonstrations exercise it.

## Where the demonstrations started, and a prior

Section 5 of the output fits the reward twice more. Both fits start from where the demonstrations
began. The second also puts a prior on the weights.

**The starts.** The fit above compares the demonstrations with a policy started as the grid starts
episodes, but Ziebart et al. (2008) start the policy where the demonstrations started, with
`start_distribution(demos, env.n_states())`. That closes most of the gap. From the grid's starts the
expert's own policy expects a discounted goal count of 0.511, against the demonstrations' 0.547;
from the demonstrations' starts it expects 0.540. The rest is the luck of the slips. The fit still
does not converge: after 200 steps the gradient is 0.22 rather than 0.37, and the weights are 8.8
times the length of the true ones rather than 10.8. Its best policy loses 0.075 of the true reward
on its grid and 1.24 on the new one.

**Why it still does not converge.** Even with the counts exactly right, the expert is the best
policy of the true reward, so its feature counts are as far as any policy can go in the direction of
the true weights: they lie on the edge of what policies can reach. A soft policy, which takes every
action sometimes, reaches that edge only as its weights go to infinity. So, without a prior,
maximum-entropy IRL of an optimal, deterministic expert has no maximum to converge to, however many
demonstrations it is given.

**The prior.** A standard normal prior on the weights turns the fit into a most-probable estimate
with a penalty of \f$\frac{1}{2m} \lVert w \rVert^2\f$ for \f$m\f$ demonstrations, `l2 = 1.0 / m`
in MaxEntIRLConfig, 0.02 here; with more demonstrations the prior counts for less. The objective
then has a maximum, and the gradient comes down to the tolerance after 1398 steps. The answer
barely changes: the weights are 8.4 times the true ones, in the same direction (cosine 0.64), and
their best policy loses the same 0.075 and 1.24. The prior makes the fit converge; it does not make
the reward better.

With fresh draws of 5, 50 and 500 demonstrations, each from its own starts and with its own prior,
5 and 50 converge, after 122 and 1183 steps. 500, with a prior of only 0.002, does not within 5000
steps, but its reward is the best of the example: its best policy loses 0.015 of the true reward on
its grid and 0.090 on the new one, where the 500 of section 4 lose 1.24. Whether the starts or the
longer fit makes that difference, this example does not show.

## Running the example

@code{.sh}
./max_entropy_irl [--demonstrations 50] [--iterations 200]
python examples/tools/feature_grid_gif.py feature_grid_new_grid.txt \
    --demonstrations expert_new_grid.csv --title "the true reward" \
    --demonstrations maxent_new_grid.csv --title "maximum-entropy IRL" \
    --demonstrations apprenticeship_new_grid.csv --title "apprenticeship learning, last weights" \
    --episodes 1,0 --out max_entropy_irl.gif
@endcode

It takes about three seconds: each step is a soft value iteration on 80 cells, 200 steps for each
fit of sections 2 to 4 and up to 5000 for those of section 5 with the prior.

## Output

@code
1. The expert's feature expectations, discount 0.95, from 50 demonstrations
   road 7.651 grass 1.289 water 0.112 goal 0.547

2. Gradient ascent on the log-likelihood, from weights of 0
     step   gradient   log-likelihood   EVD of its best policy   cosine to the true weights
        0     6.9565         -27.2376                   0.8529                              -
        1     6.4165         -22.7528                   3.5313                           0.39
        2     6.3462         -18.7951                   2.6311                           0.47
        3     6.3362         -14.9018                   2.5909                           0.51
        4     5.7766         -11.0846                   2.5877                           0.53
       25     1.0417          -2.8028                   0.0864                           0.61
       50     0.6915          -1.7759                   0.0863                           0.62
       75     0.5554          -1.3450                   0.0863                           0.63
      100     0.4825          -1.1094                   0.0863                           0.63
      125     0.4375          -0.9658                   0.0852                           0.63
      150     0.4074          -0.8735                   0.0994                           0.64
      175     0.3861          -0.8129                   0.0994                           0.64
      200     0.3705          -0.7736                   0.0994                           0.64
   stopped after 200 steps; the expert itself has a log-likelihood of 0

3. The reward it recovered (weights of unit length)
                                        road  grass  water   goal
   the true reward                     -0.03  -0.21  -0.69  +0.69
   maximum-entropy IRL                 -0.46  -0.62  -0.62  +0.09   cosine 0.64
   apprenticeship learning, last       -0.57  -0.58  -0.57  +0.09   cosine 0.59
   maximum-entropy IRL, as found       -7.24  -9.77  -9.76  +1.34
   10.8 times the length of the true weights: the scale says how sure the expert is

4. On a grid the expert never saw: the EVD of the best policy of each reward
                                        its grid   new grid
   the true reward                        0.0000     0.0000
   maximum-entropy IRL                    0.0994     1.3439
   apprenticeship learning, last          1.4846     1.6709
   only the goal                          1.0550     1.8114
   moving at random                       3.7873     4.5703

   and with more or fewer demonstrations
   demonstrations   its grid   new grid     cosine
                5     0.0812     1.3439       0.66
               50     0.0753     1.1495       0.66
              500     0.0753     1.2415       0.64

5. From where the demonstrations started, not from the grid's own starts
   the discounted count of the goal: 0.547 in the demonstrations; the expert's policy
   expects 0.511 from the grid's starts and 0.540 from the demonstrations'
     step   gradient   log-likelihood   EVD of its best policy   cosine to the true weights
       25     0.8713          -3.0802                   0.1073                           0.60
       50     0.5460          -2.0706                   0.0866                           0.62
       75     0.4165          -1.6150                   0.0866                           0.63
      100     0.3439          -1.3450                   0.0769                           0.63
      125     0.2970          -1.1637                   0.0769                           0.63
      150     0.2642          -1.0323                   0.0753                           0.64
      175     0.2399          -0.9322                   0.0753                           0.64
      200     0.2212          -0.8529                   0.0753                           0.64
   stopped after 200 steps
                                        road  grass  water   goal
   from the demonstrations' starts     -0.39  -0.68  -0.62  +0.08   cosine 0.64
   8.8 times the length of the true weights; EVD of its best policy 0.0753 on its grid, 1.2415 on the new one

   and with a standard normal prior on the weights, an L2 penalty of 0.020, for up to 5000 steps
     step   gradient   log-likelihood   EVD of its best policy   cosine to the true weights
      500     0.0144          -0.9731                   0.0753                           0.64
     1000     0.0009          -0.9361                   0.0753                           0.64
     1398     0.0001          -0.9339                   0.0753                           0.64
   the gradient came down to the tolerance after 1398 steps
                                        road  grass  water   goal
   with the prior                      -0.39  -0.67  -0.62  +0.08   cosine 0.64
   8.4 times the length of the true weights; EVD of its best policy 0.0753 on its grid, 1.2415 on the new one

   both, with more or fewer demonstrations
   demonstrations   its grid   new grid     cosine  converged
                5     0.1205     1.3483       0.60  122 steps
               50     0.0753     1.1495       0.66 1183 steps
              500     0.0153     0.0898       0.68         no

   wrote expert_new_grid.csv, maxent_new_grid.csv, apprenticeship_new_grid.csv and feature_grid_new_grid.txt
@endcode

## The code

\include max_entropy_irl/max_entropy_irl.cpp
