\page bitrl_examples Examples

The examples of bitrl, in the order they build on each other: the basic ideas of reinforcement
learning, the PyTorch C++ API that the deep methods use, running experiments, the environments,
and then the algorithms, from bandits to deep reinforcement learning. Most of the environments are
Gymnasium's, which run on the <a href="https://github.com/pockerman/bitrl-rest-api">bitrl-rest-api</a>
server, so start it before you run the examples that use them, for example with
`docker run -p 8001:8001 ghcr.io/pockerman/bitrl-rest-api:1`. The examples talk to it at
`http://0.0.0.0:8001/api/v1`.

## The basics

Estimating with samples, returns and Markov chains, which the algorithms below are built on.

- \ref bitrl_example_monte_carlo_integration
- \ref bitrl_example_importance_sampling
- \ref bitrl_example_discounted_returns
- \ref bitrl_example_markov_chain

## The PyTorch C++ API

bitrl's deep reinforcement learning uses libtorch, PyTorch's C++ API.

- \ref bitrl_example_pytorch_tensors
- \ref bitrl_example_pytorch_linear_regression
- \ref bitrl_example_pytorch_custom_model
- \ref bitrl_example_pytorch_policy_network
- \ref bitrl_example_cuda_vector_addition

## Experiments

Keeping what training learns, and logging how it went.

- \ref bitrl_example_export_policy
- \ref bitrl_example_log_experiment
- \ref bitrl_example_tensorboard

## Environments

- \ref bitrl_example_grid_world
- \ref bitrl_example_connect2
- \ref bitrl_example_gymnasium_part_1
- \ref bitrl_example_gymnasium_part_2
- \ref bitrl_example_gymnasium_part_3
- \ref bitrl_example_gym_walk

## Multi-armed bandits

- \ref bitrl_example_multi_armed_bandits
- \ref bitrl_example_softmax_bandits

## Dynamic programming

- \ref bitrl_example_iterative_policy_evaluation
- \ref bitrl_example_policy_iteration
- \ref bitrl_example_value_iteration

## Monte Carlo methods

- \ref bitrl_example_first_visit_monte_carlo

## Temporal difference learning

- \ref bitrl_example_sarsa
- \ref bitrl_example_q_learning
- \ref bitrl_example_expected_sarsa
- \ref bitrl_example_double_q_learning

## Deep reinforcement learning

- \ref bitrl_example_dqn
- \ref bitrl_example_dqn_experience_replay
- \ref bitrl_example_reinforce
- \ref bitrl_example_reinforce_baseline
- \ref bitrl_example_a2c
- \ref bitrl_example_ppo_cartpole
- \ref bitrl_example_ppo_lunar_lander
- \ref bitrl_example_ppo_parallel_rollouts
- \ref bitrl_example_ppo_distributed

## Robotics

bitsim's robots, simulated with Chrono. These need bitsim built with Chrono.

- \ref bitrl_example_chrono_smc_system
- \ref bitrl_example_chrono_rl_env
- \ref bitrl_example_mcts_line_following

## Multi-agent

Several agents in one environment, each acting on what it observes. The trainings and
simulations that do not depend on each other run in parallel, on bitsim's thread pool.

- \ref bitrl_example_multi_agent_grid_world
- \ref bitrl_example_multi_robot_navigation

## Distributed multi-agent

Every agent in a participant of its own, a thread, a process or a machine, meeting the others
through bitsim's transports, MQTT for one. Every participant holds a copy of the environment, and
only the actions travel, so the agents learn and drive exactly as they do in one process.

- \ref bitrl_example_distributed_independent_learners
- \ref bitrl_example_distributed_robot_navigation

## Evolution strategies

A search for the weights of a policy that needs only the returns of episodes, no gradients. The
episodes of a generation do not depend on each other, so they run on all the threads, or on several
ranks that exchange only the returns.

- \ref bitrl_example_es_cart_pole_swing_up
- \ref bitrl_example_es_distributed

## Partial observability

Environments the agent sees only in part: the wrappers in `bitrl/envs/pomdp` hide components of
an observation, add noise to it, or give the agent the last few observations; Tiger, the T-maze
and the hallway give their model; a belief kept with Bayes' rule, and QMDP and point-based value
iteration that plan with it; POMCP, which plans by simulation with a belief of particles; and what
a policy needs to remember to act in them, a window of observations or a memory that PPO trains, with a critic that may read the full state; and a robot in a warehouse that acts with a memory or with a particle filter, in a kinematic
model and in Project Chrono.

- \ref bitrl_example_masked_cart_pole
- \ref bitrl_example_tiger
- \ref bitrl_example_t_maze
- \ref bitrl_example_hallway
- \ref bitrl_example_pomcp
- \ref bitrl_example_recurrent_ppo
- \ref bitrl_example_asymmetric_ppo
- \ref bitrl_example_warehouse_robot
- \ref bitrl_example_chrono_warehouse_robot

## Inverse reinforcement learning

Rewards recovered from the demonstrations of an expert, and the policies trained on them: a grid
of terrain with known dynamics and a reward made of the features of its cells, demonstrations
recorded from any policy and saved as CSV, and an environment with its reward replaced by a
learned one; behaviour cloning, with a table and with a network, and DAgger; linear programming
IRL, the reward under which the expert's whole policy wins by the widest margin; apprenticeship
learning, which matches the expert's feature expectations; maximum-entropy IRL, which recovers
the expert's reward and takes it to a new grid, with a linear reward and with a network; T-REX
and D-REX, which learn a reward from demonstrations ranked worse to better, and can do better than
the best of them; learning from preferences while PPO learns, from a labeller who only compares
pieces of behaviour; GAIL, which imitates without the dynamics, by a game between a discriminator
and PPO; and AIRL, which recovers a robot's reward from a scripted controller for a new policy to
train on, and a reward that still leads to the goal after a maze's wall has moved.

- \ref bitrl_example_expert_demonstrations
- \ref bitrl_example_behaviour_cloning
- \ref bitrl_example_linear_programming_irl
- \ref bitrl_example_apprenticeship_learning
- \ref bitrl_example_max_entropy_irl
- \ref bitrl_example_deep_max_entropy_irl
- \ref bitrl_example_ranked_demonstrations
- \ref bitrl_example_preferences_cartpole
- \ref bitrl_example_gail_cartpole
- \ref bitrl_example_airl_warehouse
- \ref bitrl_example_airl_transfer

## Board games

Two-player games, seen from the player to move: Connect2 and tic-tac-toe, as m,n,k-games, solved
exactly by minimax, the perfect player that the search and AlphaZero examples are measured against;
Monte Carlo tree search with AlphaZero's PUCT rule, with random rollouts and with exact values; and
AlphaZero, which learns both games by playing itself.

- \ref bitrl_example_minimax_games
- \ref bitrl_example_mcts_tic_tac_toe
- \ref bitrl_example_alphazero_games
