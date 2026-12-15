\page bitrl_example_airl_warehouse AIRL: a robot's reward from a scripted controller, and a new policy trained on it

The last of the inverse RL examples takes the methods to the robot of
\ref bitrl_example_warehouse_robot, whose state is continuous and whose dynamics are known only by
stepping it. Adversarial inverse RL (Fu, Luo and Levine, 2018) is GAIL with a discriminator of a
fixed form, which leaves behind a reward of the state. The reward is then handed to a fresh PPO
agent, which never sees the expert or the warehouse's own reward.

![The first test start: the scripted expert drives between the shelves to the goal in 46 steps; the PPO agent trained on the recovered reward goes round under the lower shelf and up the right-hand side, and gets there in 51. It reaches the goal from 19 of the 100 test starts.](airl_warehouse.gif)

## What you need

bitrl built with libtorch, which it is by default. The method is
\ref bitrl::rl::irl::AIRLDiscriminator "AIRLDiscriminator" and its reward
\ref bitrl::rl::irl::AIRLReward "AIRLReward", with the recurrent PPO of
\ref bitrl_example_warehouse_robot, here without a memory.

## The robot and the expert

The robot is told its pose, \f$(x/8, y/5, \cos\psi, \sin\psi)\f$, and sees its 12 range beams, as
the first agent of \ref bitrl_example_warehouse_robot does. It drives forward 0.15 m or turns by
30 degrees, with noise. The warehouse's reward charges every step, pays the metres by which a step
brings the robot closer to the goal along the free floor, and pays 1 at the goal.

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

with \f$\pi\f$ the policy being trained, and \f$g\f$ and \f$h\f$ two networks of where the robot
is. The policy's reward is the logit of \f$D\f$, \f$f - \log \pi(a \mid s)\f$. At the optimum
\f$f\f$ is the advantage of the expert. \f$h\f$ is a potential that takes up the shaping, and
\f$g\f$ is left with a reward of the state, which can be used to train another policy. On a step
that ends the episode at the goal, \f$h(s')\f$ is left out: nothing follows it. A step cut short
by the limit of 300 keeps it. To tell the two apart, \ref bitrl::envs::irl::LearnedReward
"LearnedReward" now also takes a reward of four arguments, the fourth being whether the step
ended the episode at a terminal state.

@code{.cpp}
AIRLDiscriminatorConfig config;
config.gamma = 0.99;
config.inputs = {0, 1}; // g and h read x / 8 and y / 5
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

Three agents are trained, each for 1000 iterations of 128 steps in each of 8 robots:
- PPO on the warehouse's own reward;
- AIRL;
- a fresh PPO agent on \f$g\f$ alone, the reward AIRL recovered.

## What it found

From 100 starts none of them trained on, with the most likely action at every step:

| policy                          | reached | steps |
| ------------------------------- | ------: | ----: |
| the expert                      | 100     | 54.0  |
| PPO, the warehouse's reward     | 98      | 53.1  |
| AIRL's policy                   | 62      | 38.6  |
| PPO, the reward AIRL recovered  | 19      | 39.2  |

The steps are the mean over the episodes that reached the goal. The AIRL agents reach it from
fewer starts, which are not a fair sample of them, so their means cannot be compared with the
expert's.

AIRL's own policy imitates the expert well enough to reach the goal from 62 starts. The reward it
leaves behind teaches much less: the fresh agent trained on \f$g\f$ reaches it from 19.

The reward map shows why. Section 4 of the output puts \f$g\f$ on a grid of 0.1 m of the free
floor, in reward_map.csv. Its correlation with the distance to the goal is -0.03: it does not say
"closer is better". It is highest, about -1.2 to -1.6, along the expert's way from the door in the
wall to the goal. It is lowest, -5 to -7, in the bottom right-hand corner under the shelves, where
the expert never goes. And it is lower at the goal, -1.04, than at the start of a demonstration,
-0.27. So \f$g\f$ marks *where the expert went* more than *what it wanted*. That is the
disentanglement failing. 20 demonstrations cover only part of the floor, and the discriminator only
has to tell the expert's steps from the policy's, which a map of where the expert goes does well
enough.

The settings are the first ones tried: the discriminator's networks, its ten steps of Adam after
every iteration, and the 20 demonstrations. They were not tuned.

## Running the example

@code{.sh}
./airl_warehouse [--demonstrations 20] [--iterations 1000] [--tests 100]
python examples/tools/warehouse_robot_gif.py expert.csv learned_reward.csv \
    --title "the scripted expert" --title "PPO on the reward AIRL recovered" \
    --map warehouse_map.csv --out airl_warehouse.gif
@endcode

It takes about 6 minutes: AIRL 3 minutes, each PPO agent about 1.5.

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
      in 77.7 s
   AIRL
      iteration  100:   6 episodes, mean  158.8 steps
      iteration  200:  14 episodes, mean  102.8 steps
      iteration  300:  11 episodes, mean  128.5 steps
      iteration  400:  16 episodes, mean   78.2 steps
      iteration  500:  16 episodes, mean   78.4 steps
      iteration  600:  10 episodes, mean   95.6 steps
      iteration  700:  14 episodes, mean   74.1 steps
      iteration  800:  10 episodes, mean   68.8 steps
      iteration  900:  12 episodes, mean   80.3 steps
      iteration 1000:  12 episodes, mean   80.9 steps
      in 185.4 s
   PPO, the reward AIRL recovered
      iteration  100:   2 episodes, mean  290.5 steps
      iteration  200:   7 episodes, mean  150.7 steps
      iteration  300:   6 episodes, mean  208.5 steps
      iteration  400:   8 episodes, mean  268.6 steps
      iteration  500:   6 episodes, mean  205.7 steps
      iteration  600:   8 episodes, mean  265.6 steps
      iteration  700:   8 episodes, mean  161.1 steps
      iteration  800:   6 episodes, mean  169.2 steps
      iteration  900:   3 episodes, mean  212.3 steps
      iteration 1000:   5 episodes, mean  246.2 steps
      in 97.0 s

3. From 100 starts none of them trained on, the greedy policy
                                              reached    steps
   the expert                            100 of 100     54.0
   PPO, the warehouse's reward            98 of 100     53.1
   AIRL's policy                          62 of 100     38.6
   PPO, the reward AIRL recovered         19 of 100     39.2
   steps: the mean steps of the episodes that reached the goal

4. The reward AIRL recovered, g, on a grid of 0.1 m of the free floor
   2531 cells; correlation of g with the distance to the goal: -0.03
   g at the start of a demonstration -0.272, at the goal -1.044

   wrote warehouse_map.csv, expert.csv, learned_reward.csv and reward_map.csv
@endcode
