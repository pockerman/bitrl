\page bitrl_example_ppo_lunar_lander PPO on LunarLander

This example trains an agent to land the lander of _LunarLander_ from
<a href="https://gymnasium.farama.org/environments/box2d/lunar_lander/">Gymnasium</a> with proximal policy
optimization (PPO). It uses the continuous version of the environment, `LunarLanderContinuous` in its `v3`
form: the agent sets the throttle of the main engine and of the side engines, two numbers between -1 and 1,
instead of picking one of four discrete actions. The observation has 8 numbers: the position, velocity, angle
and angular velocity of the lander, and whether each of its legs touches the ground.

The environment runs on the <a href="https://github.com/pockerman/bitrl-rest-api">bitrl-rest-api</a> server,
which the example talks to over HTTP at `http://0.0.0.0:8001/api/v1`, so start the server first.

## PPO

PPO is an actor-critic method, like A2C in \ref bitrl_example_a2c. The actor is the policy, and the critic
estimates the value of a state, which gives the advantage of an action: how much better its return was than the
critic expected. A plain policy gradient step can change the policy so much that it gets worse and does not
recover. PPO limits the step. With the ratio \f$\rho = \pi_{\theta}(\alpha | s) / \pi_{\theta_{old}}(\alpha | s)\f$
of the new and the old probability of an action and its advantage \f$A\f$, it maximises

\f[
\min\left( \rho A, \; \mathrm{clip}(\rho, 1 - \epsilon, 1 + \epsilon) A \right) ,
\f]

so moving \f$\rho\f$ further than \f$\epsilon\f$ from 1 brings no more gain. Because of that it can make several
passes over the same batch of experience.

## The networks

The actor, `ActorNet`, has two hidden layers of 128 and 64 units with \f$\tanh\f$, and gives the mean of a normal
distribution for each of the two actions. The log of its standard deviation is a learned parameter of its own,
the same in every state, that starts at -0.5, a standard deviation of 0.6, and stays between -5 and 0.5. The actor
samples an action from that distribution and squashes it into \f$[-1, 1]\f$ with \f$\tanh\f$; the log probability
of the action is corrected for the squashing. One function, `squashed_log_prob`, computes that log probability both
when the actor collects an action and when PPO updates it, from the squashed action alone. If collection used the
unsquashed sample instead, the two would disagree for every sample beyond \f$\tanh^{-1}(1 - 10^{-6}) \approx 7.25\f$,
the largest value the update can recover in float32. The ratio \f$\rho\f$ would then be off before any update,
by an amount that grows as the standard deviation shrinks, and could overflow. A standard deviation that the network can raise in every state, as
an earlier version of this example had, grows until \f$\tanh\f$ squashes almost every action to -1 or 1, and the
lander only learns to fire its engines at full throttle. The critic, `CriticNet`, has hidden layers of 128 and 256
units and one output, the value of the state.

\ref bitrl::rl::algos::pg::PPOSolver "PPOSolver" trains both with Adam and a learning rate of \f$3 \cdot 10^{-4}\f$,
on the CPU, with \f$\gamma = 0.99\f$, a clip \f$\epsilon\f$ of 0.2, 4 passes over each episode and normalised
advantages. It clips the norm of the actor's gradient to 0.5 before every step; with `--clip-critic` it clips the
critic's to 0.5 as well, which on LunarLander makes the result much worse, as the section *Clipping the critic too*
below shows. The example trains for 2000 episodes of at most 1000 steps, the limit of Gymnasium's LunarLander;
every episode starts from the next seed, so from a different terrain and push.

## The learned policy

| ![PPO landing the lander](ppo_lunar_lander.gif) |
|:--:|
| **One of the greedy landings: on its legs at the right edge of the pad, a return of 217.** |

The mean return of the training episodes, 200 at a time, went -133, -24, -21, -14, 41, 144, 152, 153, 156, 153. The
training took about 37 minutes, almost all of it in the HTTP requests to the server. After training the example
lands 10 times with the greedy policy, \f$\tanh\f$ of the mean, each from the next seed, prints the returns, and
writes the actions of every landing to `episode_<k>.csv`, at full precision: a landing is chaotic, and a replay
from rounded actions drifts away from it.

| Landing | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
| ------- | - | - | - | - | - | - | - | - | - | - |
| Return | 217 | 235 | 232 | 216 | 296 | 256 | 250 | 250 | 150 | 219 |

None of the ten crashes, and nine score 200 or more; landing 8 uses all 1000 steps and scores 150. The mean return
is 232, above the 200 at which LunarLander counts as solved. That is ten landings after one training run with one
seed, so another seed may do worse. The GIF is landing 0:

@code{.sh}
python examples/tools/episode_gif.py --env LunarLanderContinuous-v3 --actions episode_0.csv --max-steps 1000 --fps 50 --out ppo_lunar_lander.gif
@endcode

## Clipping the critic too

`PPOConfig` can clip the critic's gradient as well as the actor's, with `clip_critic_grad` and
`max_grad_norm_critic`. It is an option because it helps on some problems and hurts on others, and LunarLander is one
it hurts. Run the example with `--clip-critic` to clip both to 0.5:

@code{.sh}
./ppo_lunar_lander                  # clip the actor's gradient only: the results above
./ppo_lunar_lander --clip-critic    # clip the critic's gradient too
@endcode

The two runs, side by side, with the same seed and everything else the same. The training columns are means over
200 episodes at a time:

| Episodes | 0–199 | 200–399 | 400–599 | 600–799 | 800–999 | 1000–1199 | 1200–1399 | 1400–1599 | 1600–1799 | 1800–1999 |
| -------- | ----- | ------- | ------- | ------- | ------- | --------- | --------- | --------- | --------- | --------- |
| Return, actor only | -133 | -24 | -21 | -14 | 41 | 144 | 152 | 153 | 156 | 153 |
| Return, actor and critic | -170 | -29 | 53 | 81 | 122 | 106 | 80 | 107 | 43 | 6 |
| Steps, actor only | 307 | 569 | 966 | 972 | 953 | 900 | 966 | 891 | 927 | 845 |
| Steps, actor and critic | 389 | 494 | 698 | 607 | 722 | 587 | 416 | 589 | 223 | 99 |
| Critic loss, actor only | 4707 | 1004 | 418 | 178 | 197 | 329 | 168 | 374 | 304 | 510 |
| Critic loss, actor and critic | 8886 | 856 | 990 | 1437 | 1009 | 1704 | 1841 | 1279 | 992 | 471 |

| Greedy landing | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | Mean |
| -------------- | - | - | - | - | - | - | - | - | - | - | ---- |
| Actor only | 217 | 235 | 232 | 216 | 296 | 256 | 250 | 250 | 150 | 219 | **232** |
| Actor and critic | -66 | -16 | -18 | -13 | -70 | 0 | -64 | -21 | -8 | -24 | **-30** |

With the critic clipped, the agent learns faster at first, peaks around episode 1000, then falls apart: by the end
its episodes last about 100 steps, and every greedy landing crashes within 54 to 95 steps. Nothing overflows; the
log and the files have no NaN or infinite values. The critic's loss tells why. LunarLander's returns are in the
hundreds, so the critic's loss, and its gradient, are large; a norm of 0.5 cuts each of its steps so short that it
falls behind the returns, and its loss stays 3 to 10 times higher than in the run without the clip. A critic that is
wrong gives wrong advantages, and those eventually steer the actor to a worse policy. Clipping the critic suits
problems whose returns, and so whose value targets, are small, or a larger `max_grad_norm_critic` that only cuts off
rare spikes; scaling the returns before the critic learns them is the other way round it. Like the results above,
these are single runs with one seed.

## What it writes

After training, the example writes what the solver recorded to four files in `experiments/1/`, in the directory
it runs from. Each has an index and a value per row:

| File | What |
| ---- | ---- |
| `policy_loss.csv` | the total loss: the loss of the actor, plus half the loss of the critic, minus 0.01 times the entropy |
| `critic_loss.csv` | the loss of the critic |
| `rewards.csv` | the rewards |
| `episode_duration.csv` | how many steps the episodes lasted |

## The driver code

\include ppo_lunar_lander/ppo_lunar_lander.cpp
