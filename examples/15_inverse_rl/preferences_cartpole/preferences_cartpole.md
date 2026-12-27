\page bitrl_example_preferences_cartpole Learning from preferences while PPO learns, on CartPole

Sometimes nobody can demonstrate the behaviour or write its reward, but someone can tell which of
two pieces of behaviour is better. Christiano et al. (2017) learn the reward from such comparisons
while the policy learns: the policy is trained on the reward learned so far, short segments of its
own episodes are shown in pairs to a labeller, and the reward is fitted again to all the answers.
Here the labeller wants the pole up *and* the cart near the centre of the track, which CartPole's
own reward does not ask for, and it never says so: it only compares.

![PPO trained on CartPole's own reward keeps the pole up with the cart well left of the centre; PPO trained on the reward learned from the labeller's comparisons keeps it up nearer the centre.](preferences_cartpole.gif)

## What you need

Nothing beyond bitrl. The reward is a
\ref bitrl::rl::irl::PreferenceEnsemble "PreferenceEnsemble" of three
\ref bitrl::rl::irl::PreferenceReward "PreferenceReward" networks, the learner the PPO of
\ref bitrl_example_ppo_cartpole, with its actor and critic, unchanged, and
\ref bitrl::envs::irl::LearnedReward "LearnedReward" puts the learned reward in place of CartPole's.

## The loop

The labeller is synthetic, as in the paper's own benchmarks. It scores every state a segment entered
with \f$1 - (x / 2.4)^2\f$, 1 at the centre and 0 at the edge of the track, and prefers the segment
with the larger sum. A segment is 25 steps of an episode, or all of a shorter one, so a segment in
which the pole fell is shorter and scores less: the labeller wants the pole up too.

Every five episodes of PPO:

1. 40 candidate pairs of segments are cut from those five episodes.
2. The three reward models, each \f$r_\theta(s)\f$ with one hidden layer of 32, say how likely each is
   to prefer the first segment of each pair, and the 10 pairs on which they disagree most go to the
   labeller.
3. The three models are fitted again, three passes over every comparison so far, with the
   Bradley-Terry loss.
4. PPO's reward becomes the mean of the three, divided by its spread over the states of those five
   episodes.

The paper also subtracts the mean. That would be wrong here: on CartPole the episode ends when the
pole falls, and only a reward that is mostly positive makes staying up worth anything.

## What it found

| | PPO, CartPole's reward | PPO, the hidden reward | PPO, preferences |
| - | -: | -: | -: |
| steps at episode 600 | 445.9 | 440.5 | 455.6 |
| \f$|x|\f$, on average | 0.794 | 0.097 | 0.295 |
| the labeller's return | 389.0 | 439.4 | 446.8 |

Each column trains PPO for 600 episodes from the same seed and tests the greedy policy in 20 episodes
with a quarter of its actions replaced by random pushes. PPO on CartPole's own reward keeps the pole
up but lets the cart drift, 0.8 from the centre on average. PPO on the labeller's hidden reward,
given to it directly, is the best learning that reward could do, and keeps the cart within 0.1. The
reward learned from 1200 comparisons does nearly as well: the pole up as long, the cart within 0.3,
and the labeller's return as high, higher at 600 episodes, though that is within the noise of a
single run; at 500 episodes it was 378 against 424.

The learned reward, divided by its spread, is about 9.7 at the centre and falls to about 4 at
\f$x = \pm 1\f$ and 1 near the edges, whatever the angle of the pole: it found what the labeller
cares about and stayed positive everywhere, so staying up still pays.

1200 labels over 600 episodes is many for a person and in line with the paper, whose MuJoCo agents
used 700 and its Atari agents 5500. How many fewer would do here, and how much the
choice of pairs by disagreement helps against pairs drawn at random, this example does not test.

## Running the example

@code{.sh}
./preferences_cartpole [--episodes 600] [--labels 10]
python examples/tools/cart_pole_gif.py ppo_episode.csv preferences_episode.csv \
    --title "PPO, CartPole's reward" --title "PPO, a reward learned from preferences" \
    --every 4 --out preferences_cartpole.gif
@endcode

`--labels` is the number of pairs the labeller is asked about every five episodes. It takes about
three minutes: three trainings of 600 episodes, and the reward models refitted 120 times.

## Output

@code
1. The labeller prefers the segment with the larger sum of 1 - (x / 2.4)^2 over the states it entered:
   the pole up, which ending the episode takes away, and the cart near the centre, x = 0

2. Training for 600 episodes; the greedy policy every 100, in 20 test episodes with 25% of its actions
   replaced by random pushes
              PPO, CartPole's reward  PPO, hidden reward      PPO, preferences       
    episode    steps  |cart|   hidden   steps  |cart|   hidden   steps  |cart|   hidden
          0     32.6   0.040     32.6     32.6   0.040     32.6     32.6   0.040     32.6
        100    399.8   1.039    301.6     25.9   0.050     25.8     51.1   0.064     51.0
        200    306.9   1.008    232.0    156.5   0.633    132.9    384.8   0.604    347.8
        300    481.4   1.128    347.3    455.9   0.427    439.2    483.9   0.146    481.1
        400    370.8   1.144    264.5    495.9   0.233    490.3    482.8   0.312    472.4
        500    483.9   0.300    472.0    427.6   0.190    424.0    382.6   0.201    378.2
        600    445.9   0.794    389.0    440.5   0.097    439.4    455.6   0.295    446.8
   steps: how long the pole stays up, of 500; |cart|: how far the cart is from the centre, on average;
   hidden: the labeller's return of an episode
   the labeller was asked about 1200 pairs

3. The learned reward, divided by its spread, as PPO saw it at the end
   cart position x                  -2.0     -1.0      0.0      1.0      2.0
   pole at +0.0 rad, still         1.526    4.095    9.676    3.763    0.848
   pole at +0.1 rad, still         1.538    4.128    9.687    3.770    0.844
   pole at -0.1 rad, still         1.517    4.066    9.656    3.757    0.853

   wrote ppo_episode.csv and preferences_episode.csv in 168 s
@endcode

## The code

\include preferences_cartpole/preferences_cartpole.cpp
