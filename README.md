<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/bitrl_logo_dark.svg">
    <img src="images/bitrl_logo.svg" alt="bitrl" width="380">
  </picture>
</p>

[![Build bitrl](https://github.com/pockerman/bitrl/actions/workflows/build.yml/badge.svg)](https://github.com/pockerman/bitrl/actions/workflows/build.yml) [![Release](https://github.com/pockerman/bitrl/actions/workflows/release.yml/badge.svg)](https://github.com/pockerman/bitrl/actions/workflows/release.yml)

_bitrl_ is a C++20 library for reinforcement learning. It has environments, among them grid worlds,
Connect2, multi-armed bandits, robots simulated in Chrono, and Gymnasium's environments over a REST API,
and the algorithms that learn in them, from dynamic programming to proximal policy optimization. Its deep
reinforcement learning uses <a href="https://pytorch.org/cppdocs/">libtorch</a>, the C++ API of PyTorch.
bitrl is built on <a href="https://github.com/pockerman/bitsim">bitsim</a>, a library for robots, and the
documentation of both is <a href="https://pockerman.github.io/bitsim_bitrl_docs/index.html">here</a>.

<table>
  <tr>
    <td width="50%"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_mcts_line_following.html"><img src="examples/10_robotics/mcts_line_following/mcts_line_following_search.gif" alt="Monte Carlo tree search weighing the commands of a robot"></a></td>
    <td width="50%"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_mcts_line_following.html"><img src="examples/10_robotics/mcts_line_following/mcts_line_following_lap.gif" alt="A robot planning its way around a track with Monte Carlo tree search"></a></td>
  </tr>
  <tr>
    <td>Monte Carlo tree search drives bitsim's Chrono robot along a line and around boxes. Every 0.2 s it runs 400 simulations, 5 s ahead, in a fast model of the track. Each line is where one of the five commands leads; the robot takes the green one, and the wider an orange line, the more simulations tried its command. <a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_mcts_line_following.html">Example</a></td>
    <td>With nothing but those plans the robot goes once around the track in 47.7 s, without touching a box, faster than bitsim's hand written controller; each decision takes about 4 ms. <a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_mcts_line_following.html">Example</a></td>
  </tr>
</table>

## What is in it

| Area | What bitrl has |
| ---- | -------------- |
| Environments | grid worlds, Connect2, CartPole and a cart-pole swing-up without a server, multi-agent grid worlds and differential drive robots, multi-armed bandits, GymWalk, bitsim robots in Chrono, and Gymnasium's FrozenLake, CliffWalking, Taxi, Blackjack, CartPole, MountainCar, Pendulum, Acrobot and LunarLander over the <a href="https://github.com/pockerman/bitrl-rest-api">bitrl-rest-api</a> server |
| Dynamic programming | iterative policy evaluation, policy iteration, value iteration |
| Monte Carlo | first visit Monte Carlo, Monte Carlo tree search |
| Temporal difference | SARSA, Q-learning, expected SARSA, double Q-learning |
| Multi-agent | environments where agents act at once, a trainer, and independent Q-learning; every agent in a process or machine of its own, over MQTT |
| Policy gradients | REINFORCE, with and without a baseline, A2C, PPO, PPO from several episodes at once, played by copies of the environment on threads, and PPO over several processes or machines that average their gradients |
| Evolution strategies | the evolution strategy of Salimans et al., with antithetic pairs, rank shaping and Adam, its episodes on threads or over processes and machines that exchange only the returns; a small network that needs no libtorch |
| Partial observability | wrappers that hide components of an observation, add noise to it, give the last few observations or make them one-hot, and the hidden state for checking an agent; Tiger, the T-maze and a hallway maze, with their models; a Bayes belief, QMDP and point-based value iteration; POMCP, which needs only a simulator; PPO with a recurrent policy, a GRU or an LSTM, and a critic that reads the full state while the policy does not; a robot in a warehouse that must reach the goal without knowing where it starts |
| Inverse reinforcement learning | demonstrations recorded from any policy, rewards made of features, behaviour cloning and DAgger, linear programming IRL with its own simplex method, apprenticeship learning, maximum-entropy IRL, with a linear reward or a network, GAIL and AIRL, which train PPO on a discriminator's reward, and rewards learned from comparisons: T-REX and D-REX from ranked demonstrations, and preferences asked for while PPO learns |
| Policies | epsilon-greedy with decay, soft-max, greedy and uniform tabular policies |
| Tools | experience replay buffers, trainers, parallel runs on bitsim's thread pool, policies saved to and loaded from files, Tensorboard logging, PyTorch distributions and optimizers |

## Documentation and examples

The <a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_install.html">installation page</a> says what bitrl needs and how to build, install and use it.
Every example has a page on the documentation site that explains it, and the
<a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_examples.html">examples page</a> lists them all. Some of them at work, each GIF linked to its example:

### Algorithms

<table>
  <tr>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_multi_armed_bandits.html"><img src="examples/05_bandits/multi_armed_bandits/multi_armed_bandits.gif" alt="Thompson sampling and epsilon-greedy finding the best of five arms"></a><br>Thompson sampling and epsilon-greedy finding the best of five arms</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_softmax_bandits.html"><img src="examples/05_bandits/softmax_bandits/softmax_bandits.gif" alt="A soft-max policy on ten arms"></a><br>A soft-max policy on ten arms</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_iterative_policy_evaluation.html"><img src="examples/06_dynamic_programming/iterative_policy_evaluation/iterative_policy_evaluation.gif" alt="Iterative policy evaluation of the random policy on the slippery lake"></a><br>Iterative policy evaluation of the random policy on the slippery lake</td>
  </tr>
  <tr>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_policy_iteration.html"><img src="examples/06_dynamic_programming/policy_iteration/policy_iteration.gif" alt="Policy iteration: the optimal policy in 4 iterations"></a><br>Policy iteration: the optimal policy in 4 iterations</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_value_iteration.html"><img src="examples/06_dynamic_programming/value_iteration/value_iteration.gif" alt="Value iteration: the values spread back from the goal in 7 sweeps"></a><br>Value iteration: the values spread back from the goal in 7 sweeps</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_first_visit_monte_carlo.html"><img src="examples/07_monte_carlo/first_visit_monte_carlo/first_visit_monte_carlo.gif" alt="First visit Monte Carlo estimates of the same values from sampled episodes"></a><br>First visit Monte Carlo estimates of the same values from sampled episodes</td>
  </tr>
  <tr>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_q_learning.html"><img src="examples/08_temporal_difference/cliff_walking_compared.gif" alt="Q-learning, double Q-learning, expected SARSA and SARSA on CliffWalking"></a><br>Q-learning, double Q-learning, expected SARSA and SARSA on CliffWalking</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_dqn.html"><img src="examples/09_deep_rl/dqn/dqn.gif" alt="DQN: the shortest way around the wall and the pit"></a><br>DQN: the shortest way around the wall and the pit</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_dqn_experience_replay.html"><img src="examples/09_deep_rl/dqn_experience_replay/dqn_experience_replay.gif" alt="DQN with experience replay on random boards: 85 of 100 solved"></a><br>DQN with experience replay on random boards: 85 of 100 solved</td>
  </tr>
  <tr>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_reinforce.html"><img src="examples/09_deep_rl/reinforce/reinforce.gif" alt="REINFORCE on CartPole: 126 steps"></a><br>REINFORCE on CartPole: 126 steps</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_reinforce_baseline.html"><img src="examples/09_deep_rl/reinforce_baseline/reinforce_baseline.gif" alt="REINFORCE with a baseline: all 500 steps"></a><br>REINFORCE with a baseline: all 500 steps</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_a2c.html"><img src="examples/09_deep_rl/a2c/a2c.gif" alt="A2C: all 500 steps"></a><br>A2C: all 500 steps</td>
  </tr>
  <tr>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_ppo_cartpole.html"><img src="examples/09_deep_rl/ppo_cartpole/ppo_cartpole.gif" alt="PPO: 339 steps"></a><br>PPO: 339 steps</td>
    <td width="33%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_ppo_lunar_lander.html"><img src="examples/09_deep_rl/ppo_lunar_lander/ppo_lunar_lander.gif" alt="PPO on LunarLander: 9 of 10 landings"></a><br>PPO on LunarLander: 9 of 10 landings</td>
  </tr>
</table>

### Multi-agent

<table>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_multi_agent_grid_world.html"><img src="examples/11_multi_agent/multi_agent_grid_world/multi_agent_grid_world.gif" alt="Two independent Q-learners share a corridor one cell wide"></a><br>Independent Q-learning: one agent waits while the other crosses the corridor</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_multi_robot_navigation.html"><img src="examples/11_multi_agent/multi_robot_navigation/multi_robot_navigation.gif" alt="Six decentralised robots cross a circle"></a><br>Six decentralised robots cross a circle without touching</td>
  </tr>
</table>

### Evolution strategies

<table>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_es_cart_pole_swing_up.html"><img src="examples/13_evolution_strategies/es_cart_pole_swing_up/es_cart_pole_swing_up.gif" alt="An evolution strategy swings a pole up and balances it"></a><br>An evolution strategy learns to swing the pole up and balance it, with a continuous force</td>
  </tr>
</table>

### Partial observability

<table>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_masked_cart_pole.html"><img src="examples/14_partial_observability/masked_cart_pole/masked_cart_pole.gif" alt="A policy that sees only the positions falls; one that also sees the positions before balances"></a><br>CartPole without its velocities: the positions alone are not enough, the positions before give them back</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_tiger.html"><img src="examples/14_partial_observability/tiger/tiger.gif" alt="The agent listens until it is sure enough where the tiger is, then opens the other door"></a><br>The tiger problem: a belief updated with Bayes' rule, and how sure to be before opening a door</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_t_maze.html"><img src="examples/14_partial_observability/t_maze/t_maze.gif" alt="Three policies at the junction of a T-maze: only the one whose window still holds the sign goes the right way both times"></a><br>The T-maze: a window of observations must reach back to the sign</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_hallway.html"><img src="examples/14_partial_observability/hallway/hallway.gif" alt="QMDP and PBVI in a maze, the cells shaded by their belief: PBVI goes where it can find out where it is"></a><br>Planning with a belief: QMDP and point-based value iteration in a maze the agent sees only around it</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_pomcp.html"><img src="examples/14_partial_observability/pomcp/pomcp.gif" alt="PBVI and POMCP in the same maze: POMCP's belief, 1000 particles, follows PBVI's Bayes belief"></a><br>Planning by simulation: POMCP, with a belief of particles and no model</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_recurrent_ppo.html"><img src="examples/14_partial_observability/recurrent_ppo/recurrent_ppo.gif" alt="A feed-forward network that sees only the positions lets the pole fall; a GRU that sees the same balances it"></a><br>A memory that is learned: PPO with a GRU balances CartPole from the positions alone</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_asymmetric_ppo.html"><img src="examples/14_partial_observability/asymmetric_ppo/asymmetric_ppo.gif" alt="A feed-forward network whose critic sees the state still falls; a GRU on noisy positions, trained with that critic, balances"></a><br>A critic that sees what the policy cannot: asymmetric actor-critic on noisy CartPole</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_warehouse_robot.html"><img src="examples/14_partial_observability/warehouse_robot/warehouse_robot.gif" alt="A GRU drives to the goal; a policy on a particle filter's estimate stays in a corner that looks like the goal's"></a><br>Acting without knowing where you are: a GRU against a particle filter in a warehouse</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_chrono_warehouse_robot.html"><img src="examples/14_partial_observability/chrono_warehouse_robot/chrono_warehouse_robot.gif" alt="The agent told its pose drives to the goal; on a particle filter's estimate it drives into a wall"></a><br>The warehouse robot in Project Chrono: motors, slipping wheels and 2000-step episodes (not learned well yet)</td>
  </tr>
</table>

### Inverse reinforcement learning

<table>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_expert_demonstrations.html"><img src="examples/15_inverse_rl/expert_demonstrations/expert_demonstrations.gif" alt="The expert keeps to the roads; a policy whose reward only wants the goal goes straight through grass and water"></a><br>An expert and its demonstrations: a grid of terrain with a reward made of features, recorded episodes, and what they say about the reward</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_behaviour_cloning.html"><img src="examples/15_inverse_rl/behaviour_cloning/behaviour_cloning.gif" alt="From starts the expert never used, its clone wanders into the grass"></a><br>Behaviour cloning, and where it breaks: a table that cannot guess, a network that can, and DAgger</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_apprenticeship_learning.html"><img src="examples/15_inverse_rl/apprenticeship_learning/apprenticeship_learning.gif" alt="From new starts, the policy apprenticeship learning found heads for the goal; a cloning table wanders"></a><br>Apprenticeship learning: a policy that matches the expert's feature expectations, and acts where the expert never went</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_max_entropy_irl.html"><img src="examples/15_inverse_rl/max_entropy_irl/max_entropy_irl.gif" alt="On a new grid, the reward maximum-entropy IRL recovered leads straight through the lake; the true reward goes round on the road"></a><br>Maximum-entropy IRL: the expert's reward, recovered and taken to a grid it never saw</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_deep_max_entropy_irl.html"><img src="examples/15_inverse_rl/deep_max_entropy_irl/deep_max_entropy_irl.gif" alt="On a new grid, the deep reward's policy keeps nearer the expert's road than the linear reward's, which cuts through a marsh"></a><br>Deep maximum-entropy IRL: a reward network for marshes, which no weighted sum of the features can express</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_gail_cartpole.html"><img src="examples/15_inverse_rl/gail_cartpole/gail_cartpole.gif" alt="The expert and the GAIL policy keep the pole up; GAIL with the logit reward drops it"></a><br>GAIL on CartPole: PPO trained on a discriminator's reward, and why its sign matters</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_airl_warehouse.html"><img src="examples/15_inverse_rl/airl_warehouse/airl_warehouse.gif" alt="The scripted expert and a PPO agent trained on the reward AIRL recovered both drive to the goal"></a><br>AIRL on the warehouse robot: a reward recovered from a scripted controller, and a fresh PPO agent trained on it</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_airl_transfer.html"><img src="examples/15_inverse_rl/airl_transfer/airl_transfer.gif" alt="After a maze's wall has moved, the expert's own policy stays at the wall; AIRL's reward, planned in the new maze, leads to the goal"></a><br>AIRL after the dynamics change: a maze's wall moves, the expert's policy is stuck, AIRL's reward still leads to the goal</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_linear_programming_irl.html"><img src="examples/15_inverse_rl/linear_programming_irl/linear_programming_irl.gif" alt="On a grid the expert never saw, the reward linear programming recovered from the features takes the same road to the goal as the true reward"></a><br>Linear programming IRL: the reward under which the expert's whole policy wins by the widest margin</td>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_ranked_demonstrations.html"><img src="examples/15_inverse_rl/ranked_demonstrations/ranked_demonstrations.gif" alt="The best demonstrator wades through water; D-REX's reward goes round it to the goal; T-REX's paces the road"></a><br>T-REX and D-REX: a reward learned from ranked demonstrations, which can do better than the best of them</td>
  </tr>
  <tr>
    <td width="50%" align="center"><a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_example_preferences_cartpole.html"><img src="examples/15_inverse_rl/preferences_cartpole/preferences_cartpole.gif" alt="PPO on CartPole's reward lets the cart drift; PPO on a reward learned from a labeller's comparisons keeps it near the centre"></a><br>Learning from preferences while PPO learns: a labeller who only compares, and a cart kept near the centre</td>
  </tr>
</table>
