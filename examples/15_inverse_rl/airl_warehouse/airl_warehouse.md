\page bitrl_example_airl_warehouse AIRL: a robot's reward from a scripted controller, and a new policy trained on it

The last of the inverse RL examples takes the methods to the robot of
\ref bitrl_example_warehouse_robot, whose state is continuous and whose dynamics are known only by
stepping it. Adversarial inverse RL (Fu, Luo and Levine, 2018) is GAIL with a discriminator of a
fixed form, which leaves behind a reward of the state. The reward is then handed to a fresh PPO
agent, which never sees the expert or the warehouse's own reward.

![The first test start: the scripted expert drives between the shelves to the goal in 46 steps; the PPO agent trained on the recovered reward g, with AIRL's shaping h, drives along under the lower shelf and up the right-hand side, and gets there in 48. It reaches the goal from 45 of the 100 test starts.](airl_warehouse.gif)

## What you need

bitrl built with libtorch, which it is by default. The method is
\ref bitrl::rl::irl::AIRLDiscriminator "AIRLDiscriminator" and its reward
\ref bitrl::rl::irl::AIRLReward "AIRLReward", with the recurrent PPO of
\ref bitrl_example_warehouse_robot, here without a memory.

## The robot and the expert

The robot is told its pose, \f$(x/8, y/5, \cos\psi, \sin\psi)\f$, and sees its 12 range beams, as
the first agent of \ref bitrl_example_warehouse_robot does. It drives forward 0.15 m or turns by
30 degrees, with noise. The warehouse's reward charges every step, pays the metres by which a step
brings the robot closer to the goal along the free floor, and pays 1 at the goal. The payment for
the metres is shaping by a potential, the distance to the goal: it leaves the best policy as it
was, and tells a policy that has not found the goal yet which way it lies.

The expert is a script. It looks at the points 0.3 m away in 36 directions, keeps those it can
reach along a clear way with 5 cm to spare, and heads for the one nearest the goal along the free
floor. It drives when it faces within 15 degrees of that heading, and turns towards it otherwise.
It reaches the goal from all 100 test starts, in 54 steps on average. Its 20 demonstrations, 1177
steps, are what AIRL learns from.

## AIRL

The discriminator tells the expert's steps from the policy's, as GAIL's does, but its logit is
fixed in form:

\f[
D(s, a, s') = \frac{e^{f(s, a, s')}}{e^{f(s, a, s')} + \pi(a \mid s)},
\qquad
f(s, a, s') = g(s') + \gamma h(s') - h(s),
\f]

with \f$\pi\f$ the policy being trained, and \f$g\f$ and \f$h\f$ two networks of the state. The
policy's reward is the logit of \f$D\f$, \f$f - \log \pi(a \mid s)\f$. At the optimum \f$f\f$ is
the advantage of the expert, \f$r(s') + \gamma V(s') - V(s)\f$: \f$h\f$ becomes the expert's
value \f$V\f$, a potential that takes up the shaping, and \f$g\f$ is left with the reward \f$r\f$
without it. On a step that ends the episode at the goal, \f$h(s')\f$ is left out: nothing follows
it. A step cut short by the limit of 300 keeps it. To tell the two apart,
\ref bitrl::envs::irl::LearnedReward "LearnedReward" also takes a reward of four arguments, the
fourth being whether the step ended the episode at a terminal state.

The two networks need different inputs. The warehouse's reward depends only on where the robot
is, so \f$g\f$ reads \f$(x, y)\f$. The value depends on the heading too: a robot facing the goal is
closer to it, in steps, than one facing away. So \f$h\f$ reads the whole pose. Given only
\f$(x, y)\f$, \f$h\f$ cannot be the value, and a turn, which does not move the robot, gives
\f$h(s') - h(s) = 0\f$ whichever way it turns.

@code{.cpp}
AIRLDiscriminatorConfig config;
config.gamma = 0.99;
config.inputs = {0, 1};               // g reads x / 8 and y / 5
config.shaping_inputs = {0, 1, 2, 3}; // h reads the pose, with cos and sin of the heading
AIRLDiscriminator discriminator(demos, 16, 3, config, reached_the_goal);
AIRLReward reward(discriminator, log_prob_of(model));
// 8 copies of LearnedReward<TruePose, AIRLReward>(TruePose(), reward) for PPO; then, after
// every iteration of PPO:
discriminator.update(reward.steps(), log_prob_of(model));
reward.clear();
@endcode

`log_prob_of(model)` gives the log-probabilities of the actions under the policy being trained, as
\ref bitrl::rl::irl::LogProbFn "LogProbFn" asks. The discriminator needs them for the expert's
steps as well as the policy's.

Five agents are trained, each for 1000 iterations of 128 steps in each of 8 robots:
- PPO on the warehouse's own reward;
- PPO on that reward without its shaping: a step cost, a cost for driving into a shelf, and 1 at
  the goal. This is the reward \f$g\f$ should recover;
- AIRL;
- a fresh PPO agent on \f$g\f$ alone;
- a fresh PPO agent on \f$g\f$ with AIRL's shaping, \f$f = g(s') + \gamma h(s') - h(s)\f$, which
  has the same best policy as \f$g\f$.

## What it found

From 100 starts none of them trained on, with the most likely action at every step:

| policy                                 | reached | steps |
| -------------------------------------- | ------: | ----: |
| the expert                             | 100     | 54.0  |
| PPO, the warehouse's reward            | 98      | 53.1  |
| PPO, that reward without its shaping   | 0       |       |
| AIRL's policy                          | 62      | 76.9  |
| PPO, AIRL's reward \f$g\f$             | 0       |       |
| PPO, \f$g\f$ with AIRL's shaping \f$h\f$ | 45    | 39.4  |

The steps are the mean over the episodes that reached the goal. The agents that reach it from
fewer starts may reach it from the easier ones, so their means cannot be compared with the
expert's.

Without its shaping, the warehouse's reward is too sparse for PPO: in 1000 iterations no agent
finds the goal from where it starts often enough to learn the way. \f$g\f$ is meant to be that
reward, and it fails the same way. That is what a disentangled reward should do: the help is in
the shaping, and AIRL puts the shaping in \f$h\f$.

\f$h\f$ has learned it. Section 4 of the output puts \f$g\f$ and \f$h\f$ on a grid of 0.1 m of the
cells the robot can reach, in reward_map.csv, and \f$h\f$, with the robot facing east, has a
correlation of -0.98 with the distance to the goal: it is the value, up to a scale and a constant,
from about -100 at the far end of the warehouse to about 0 beside the goal. With it, the fresh
agent on \f$g\f$ reaches the goal from 45 starts, without ever seeing the expert or the
warehouse's reward.

\f$g\f$ itself says little about the way to the goal: between about -1.5 and -7.5 a step, with a
correlation of 0.17 with the distance. It is lowest, -5 to -7.5, in the bottom right-hand corner
under the shelves, where the expert never goes, and -4.5 to -5.3 along the top wall of the right
half. 20 demonstrations cover only part of the
floor, and the discriminator learns \f$g\f$ and \f$h\f$ only where the expert and the policy go.
More demonstrations, from more starts, may well give a better reward, and a better agent trained
on it. The example takes `--demonstrations` to try that.

The settings are the first ones tried: the discriminator's networks, its ten steps of Adam after
every iteration, and the 20 demonstrations. They were not tuned. The only change from the first
version of this example is the inputs of \f$h\f$, which read only \f$(x, y)\f$ there. Then
\f$h\f$ learned nothing useful, PPO on \f$g\f$ with its shaping reached the goal from no start,
and PPO on \f$g\f$ alone from 19, \f$g\f$ doing a little of the shaping's work.

## Running the example

@code{.sh}
./airl_warehouse [--demonstrations 20] [--iterations 1000] [--tests 100]
python examples/tools/warehouse_robot_gif.py expert.csv learned_reward.csv \
    --title "the scripted expert" --title "PPO on g with AIRL's shaping h" \
    --map warehouse_map.csv --out airl_warehouse.gif
@endcode

It takes about 10 minutes: AIRL about 3, each of the four PPO agents 1.5 to 2.5.

## Output

@code
1. The expert: 20 demonstrations, 1177 steps; 20 reach the goal

2. Training: 1000 iterations of 128 steps in each of 8 robots
   PPO, the warehouse's reward
      iteration  100:   9 episodes, mean  115.7 steps
      iteration  200:  14 episodes, mean   67.7 steps
      iteration  300:  13 episodes, mean   92.1 steps
      iteration  400:  15 episodes, mean   56.0 steps
      iteration  500:  17 episodes, mean   52.0 steps
      iteration  600:  22 episodes, mean   52.8 steps
      iteration  700:  21 episodes, mean   50.6 steps
      iteration  800:  20 episodes, mean   50.0 steps
      iteration  900:  19 episodes, mean   53.4 steps
      iteration 1000:  20 episodes, mean   48.1 steps
      in 82.0 s
   PPO, that reward without its shaping
      iteration  100:   0 episodes, mean    0.0 steps
      iteration  200:   8 episodes, mean  300.0 steps
      iteration  300:   8 episodes, mean  300.0 steps
      iteration  400:   0 episodes, mean    0.0 steps
      iteration  500:   8 episodes, mean  300.0 steps
      iteration  600:   8 episodes, mean  300.0 steps
      iteration  700:   0 episodes, mean    0.0 steps
      iteration  800:   8 episodes, mean  300.0 steps
      iteration  900:   8 episodes, mean  300.0 steps
      iteration 1000:   0 episodes, mean    0.0 steps
      in 81.8 s
   AIRL
      iteration  100:   6 episodes, mean  249.2 steps
      iteration  200:   6 episodes, mean  112.7 steps
      iteration  300:  12 episodes, mean   79.8 steps
      iteration  400:  12 episodes, mean   82.8 steps
      iteration  500:  14 episodes, mean   67.8 steps
      iteration  600:  18 episodes, mean   73.1 steps
      iteration  700:   9 episodes, mean  104.3 steps
      iteration  800:  18 episodes, mean   63.2 steps
      iteration  900:  15 episodes, mean   64.4 steps
      iteration 1000:  13 episodes, mean   85.0 steps
      in 195.7 s
   PPO, AIRL's reward g
      iteration  100:   3 episodes, mean  300.0 steps
      iteration  200:   4 episodes, mean  300.0 steps
      iteration  300:   5 episodes, mean  300.0 steps
      iteration  400:   3 episodes, mean  300.0 steps
      iteration  500:   4 episodes, mean  300.0 steps
      iteration  600:   5 episodes, mean  300.0 steps
      iteration  700:   3 episodes, mean  300.0 steps
      iteration  800:   4 episodes, mean  300.0 steps
      iteration  900:   5 episodes, mean  300.0 steps
      iteration 1000:   3 episodes, mean  300.0 steps
      in 102.8 s
   PPO, g with AIRL's shaping h
      iteration  100:   4 episodes, mean  300.0 steps
      iteration  200:   4 episodes, mean  249.2 steps
      iteration  300:   3 episodes, mean  210.3 steps
      iteration  400:  11 episodes, mean   89.6 steps
      iteration  500:   8 episodes, mean  144.0 steps
      iteration  600:   5 episodes, mean  141.4 steps
      iteration  700:   6 episodes, mean  166.7 steps
      iteration  800:   7 episodes, mean  126.1 steps
      iteration  900:   4 episodes, mean  231.2 steps
      iteration 1000:   6 episodes, mean  213.3 steps
      in 152.6 s

3. From 100 starts none of them trained on, the greedy policy
                                              reached    steps
   the expert                            100 of 100     54.0
   PPO, the warehouse's reward            98 of 100     53.1
   PPO, that reward without its shaping    0 of 100      0.0
   AIRL's policy                          62 of 100     76.9
   PPO, AIRL's reward g                    0 of 100      0.0
   PPO, g with AIRL's shaping h           45 of 100     39.4
   steps: the mean steps of the episodes that reached the goal

4. The reward AIRL recovered, g, and its shaping, h, on a grid of 0.1 m of the free floor
   2530 cells the robot can reach; correlation with the distance to the goal: g 0.17, h -0.98 (facing east)
   g at the start of a demonstration -2.108, at the goal -1.527

   wrote warehouse_map.csv, expert.csv, learned_reward.csv and reward_map.csv
@endcode

## The code

\include airl_warehouse/airl_warehouse.cpp
