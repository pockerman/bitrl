\page bitrl_example_gail_cartpole GAIL: imitation as a game, on CartPole with PPO

The inverse RL examples so far need the dynamics of the environment, to solve it for a reward at
every step. Generative adversarial imitation learning (Ho and Ermon, 2016) does not. A
*discriminator* learns to tell the expert's state-action pairs from the policy's, and the policy is
trained by ordinary reinforcement learning, here bitrl's PPO, on a reward from the discriminator:
it is paid for passing for the expert. The policy never sees the environment's own reward.

![One test episode each: the scripted expert and the GAIL policy keep the pole up for all 500 steps; the policy GAIL trained with the logit of the discriminator lets it fall in 10.](gail_cartpole.gif)

## What you need

bitrl built with libtorch, which it is by default. The discriminator is
\ref bitrl::rl::irl::GAILDiscriminator "GAILDiscriminator", its reward
\ref bitrl::rl::irl::GAILReward "GAILReward", and the environment is CartPole simulated in the
process, so no server is needed. The expert is the scripted one of
\ref bitrl_example_behaviour_cloning.

## The game

The discriminator \f$D(s, a)\f$ is a network that gives the probability that a pair is the
expert's. It is trained by binary cross-entropy, the expert's pairs labelled 1 and the policy's 0.
The policy is trained on the reward

\f[
r(s, a) = -\log\left(1 - D(s, a)\right),
\f]

large where the discriminator takes it for the expert. The two take turns: five episodes of PPO,
then ten steps of Adam for the discriminator on the pairs those episodes visited. At the
equilibrium of the game the policy visits the same state-action pairs as the expert, and the
discriminator can do no better than a coin.

No change to PPO is needed. PPO trains on whatever reward its environment gives, so CartPole is
wrapped in a \ref bitrl::envs::irl::LearnedReward "LearnedReward" whose reward is a
`GAILReward`. It asks the discriminator for the reward of every step, and it records the pair, so
that the discriminator can train on exactly what the policy did:

@code{.cpp}
GAILDiscriminator discriminator(demos, 4, 2);
GAILReward reward(discriminator);
LearnedReward<CartPole, GAILReward> env(make_pole(1), reward);
PPOSolver<decltype(env), Actor, Critic> solver(config, actor, critic, actor_opt, critic_opt);

solver.actions_before_training_begins(env);
for (uint_t e = 0; e < episodes; ++e)
{
    solver.on_training_episode(env, e);
    if ((e + 1) % 5 == 0)
    {
        discriminator.update(reward.pairs());
        reward.clear();
    }
}
@endcode

## The survival bonus

The reward \f$-\log(1 - D)\f$ is always positive, however badly the policy imitates. So every step
the episode goes on earns something, and in CartPole, whose episodes end when the pole falls, that
alone teaches the policy to keep the pole up. CartPole's own reward is 1 a step, the same lesson.

The example therefore also trains GAIL with the logit of the discriminator,
\f$\log D - \log(1 - D)\f$, as a reward (`GAILRewardForm::LOGIT`), which is positive where the
pair looks like the expert's and negative where it does not. It carries no bonus for going on, so
it shows what the discriminator alone teaches.

## The test

Every policy is scored as in \ref bitrl_example_behaviour_cloning, by 20 test episodes of up to
500 steps in which a quarter of its actions is replaced by a random push, the same starts and pushes
for every policy. Three numbers: how long the pole stays up; *expert's*, the share of the states it
visits in which the policy would push as the expert would; and how far the cart is from the centre
on average.

The expert gives one demonstration, 500 pairs. Behaviour cloning of it lasts 381 steps against the
expert's 482, agrees with the expert in 78% of the states it visits, and lets the cart drift three
times as far.

## What it found

Over 600 episodes, the greedy policy every 100:

- GAIL with \f$-\log(1 - D)\f$ keeps the pole up for 378 steps after 100 episodes and 475 after
  200, and for all 500 by the end. It learns faster than PPO on CartPole's own reward, which is at
  134 after 100 episodes, 322 after 400, and 496 after 600. Its policy agrees with the expert in
  up to 94.5% of the states (89.1% at the end), more than behaviour cloning of the same
  demonstration, and its cart stays nearer the centre than the clone's.
- GAIL with the logit of D fails: the pole falls after about 10 steps throughout, and the policy
  pushes the expert's way in fewer than one state in ten. The likely reason is the survival bonus
  reversed: while the discriminator tells the policy from the expert, its logit is negative on the
  policy's pairs, every step costs, and the quickest way to stop paying is to drop the pole.

So the always-positive reward is not a detail. Here it helps, because the task is to survive. In
a task whose episodes end in success, such as reaching a goal, it would teach the policy to put
the goal off, and the logit form, which can be negative, teaches it to end the episode. Which form
works depends on how the task's episodes end.

How much of GAIL's success here is imitation, not survival, this example cannot fully separate:
PPO on CartPole's own reward, which knows nothing of the expert, also ends up agreeing with it in
88.6% of the states, because there are not many good ways to balance a pole.

## Running the example

@code{.sh}
./gail_cartpole [--demonstrations 1] [--episodes 600]
python examples/tools/cart_pole_gif.py expert_episode.csv gail_episode.csv gail_logit_episode.csv \
    --title "the expert" --title "GAIL, -log(1 - D)" --title "GAIL, logit of D" \
    --every 4 --out gail_cartpole.gif
@endcode

It takes about a minute: three trainings of 600 episodes, most of them 500 steps long. The GIF's
episodes have no random pushes.

## Output

@code
1. The expert: 1 demonstration, 500 state-action pairs
   20 test episodes, 25% of the actions replaced by random pushes, the same starts and pushes
   for every policy
                                     steps    expert's    |cart|
   the expert                        481.8      100.0%     0.154
   pushing at random                  20.9       48.4%     0.061
   behaviour cloning                 381.4       78.3%     0.468
   steps: how long the pole stays up, of 500; expert's: the share of the states visited in
   which the policy would push as the expert would; |cart|: how far the cart is from the centre,
   on average

2. Training for 600 episodes, the greedy policy every 100
              PPO, CartPole's reward GAIL, -log(1 - D)     GAIL, logit of D     
    episode    steps  expert |cart|   steps  expert |cart|   steps  expert |cart|
          0     32.6   60.2%  0.039     32.6   60.2%  0.039     32.6   60.2%  0.039
        100    134.0   57.4%  0.764    377.6   67.4%  1.094     11.1    9.5%  0.054
        200     59.6   61.2%  0.145    474.7   75.1%  0.736     11.1    9.5%  0.054
        300    175.2   63.2%  0.595    456.8   89.5%  0.336      9.8    8.7%  0.046
        400    321.9   70.7%  0.597    486.2   94.5%  0.176     11.1    9.5%  0.054
        500    426.7   74.7%  0.594    499.8   86.4%  0.463     10.6    9.0%  0.049
        600    496.2   88.6%  0.062    500.0   89.1%  0.356     10.3    3.9%  0.051

   wrote expert_episode.csv, gail_episode.csv and gail_logit_episode.csv
@endcode
