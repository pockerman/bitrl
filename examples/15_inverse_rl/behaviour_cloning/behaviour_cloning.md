\page bitrl_example_behaviour_cloning Behaviour cloning, and where it breaks

The simplest way to learn from demonstrations is to copy them: treat every state the expert was in
as a question and the action it took as the answer, and learn to give the same answers. That is
*behaviour cloning*. It needs no reward and no environment to practise in, and it is the baseline
every inverse RL method has to beat. This example clones the expert of
\ref bitrl_example_expert_demonstrations with a table, and a scripted CartPole expert with a
network, and looks for where copying stops working.

![From starts the expert never used, the expert takes the road round; its clone from 100 demonstrations has nothing to copy there, and wanders into the grass before it finds cells it knows.](behaviour_cloning.gif)

## What you need

Nothing beyond bitrl and libtorch. The tabular cloner is
\ref bitrl::rl::irl::TabularBehaviourCloning "TabularBehaviourCloning", the network
\ref bitrl::rl::irl::BehaviourCloning "BehaviourCloning", and DAgger's data comes from
\ref bitrl::rl::irl::record_expert_labels "record_expert_labels".

## Cloning a table

In a tabular environment the clone counts how often the expert took each action in each state,
\f$N(s, a)\f$, and acts with those frequencies:

\f[
\pi(a \mid s) = \frac{N(s, a)}{N(s)}.
\f]

@code{.cpp}
TabularBehaviourCloning clone(env.n_states(), env.n_actions());
clone.fit(record_demonstrations(env, expert, 10));
const auto a = clone.sample(s, uniform(rng));   // or clone.action(s), the most frequent
@endcode

Where the expert acted, the clone does what it did. Where it never acted, \f$N(s) = 0\f$ and there
is nothing to copy: the clone acts at random, and `clone.visited(s)` says so. That is the whole
problem. The expert's demonstrations cover the cells on its way to the goal; the clone, like the
expert, slips now and then, lands in a cell off that way, and has to guess. A wrong guess leads to
another cell the expert never saw, and the mistakes compound.

The table shows it. A clone of one demonstration knows 18 of the 80 cells, spends three steps in
four in cells it does not know, and takes 56 steps to the goal where the expert takes 15. More
demonstrations cover more cells, and the clone gets closer to the expert, but even with 100 it
spends one step in twenty guessing. Every clone gets to the goal in the end, because moving at
random on this grid does too; the return says what the detours cost.

## Starts the expert never used

The same clone of 100 demonstrations, started from the middle of the left side and from the top
right corner, where no demonstration started, spends almost half its steps in cells it does not
know, as in the GIF. The expert does not mind: its policy comes from the reward, and the reward
says what to do in every cell. The clone has only the demonstrations, and they say nothing about
cells off the expert's way. Recovering the reward, which is what the next examples do, is what
gives an answer there.

## Cloning a network

A network does not keep a table: it learns a function from the state to the action, and gives an
answer in states it never saw, the answer of states like them.
\ref bitrl::rl::irl::BehaviourCloning "BehaviourCloning" is a classifier trained by cross-entropy
on the expert's state-action pairs, with the inputs standardised by the data:

@code{.cpp}
BehaviourCloningConfig config;
config.epochs = 100;
BehaviourCloning clone(4, 2, config);              // 4 inputs, 2 actions
clone.fit(record_demonstrations(pole, expert, 5));
const auto a = clone.action(state);
@endcode

The CartPole expert is a scripted controller that pushes the way that brings the pole and the cart
back, a linear rule of the four state variables. To test the clones away from the expert's own
states, a quarter of the actions in the tests are replaced by a random push, the same pushes for
every policy, so the pole swings further than the expert ever lets it.

The clone of a single episode, 500 state-action pairs, still balances the pole for 462 steps of
500 on average, against the expert's 486; five episodes are enough to match the expert. The
expert's rule is smooth, and a network that has learned it near the upright gives nearly the same
answer further out. That is the case behaviour cloning is good at.

## DAgger

DAgger (Ross, Gordon and Bagnell, 2011) attacks compounding errors at their source: it trains the
clone on the states the clone reaches, not only on those the expert reaches. Each round plays the
clone, asks the expert what it would have done in every state the clone visited, adds those
answers to the data, and trains again:

@code{.cpp}
auto data = record_demonstrations(pole, expert, 1);
clone.fit(data);
for (uint_t round = 0; round < 4; ++round)
{
    for (const auto &t : record_expert_labels(pole, clone_policy, expert, 2, seed + round))
        data.add(t);
    clone.fit(data);
}
@endcode

\ref bitrl::rl::irl::record_expert_labels "record_expert_labels" follows the clone but records the
expert's action in each state, so the trajectories it returns are labelled data, not episodes of
the expert. After one round the clone is as good as the expert. The gap was small to begin with:
DAgger matters where a clone goes astray, and needs an expert that can be asked about any state,
which a scripted controller is and a person often is not.

## Running the example

@code{.sh}
./behaviour_cloning [--tests 500] [--epochs 100]
python examples/tools/feature_grid_gif.py feature_grid_new_starts.txt \
    --demonstrations expert_new_starts.csv --title "the expert, from new starts" \
    --demonstrations clone_100_new_starts.csv --title "its clone from 100 demonstrations" \
    --episodes 1,6,2 --out behaviour_cloning.gif
@endcode

It takes about 20 seconds, most of it training the networks.

## Output

@code
1. The grid of expert_demonstrations: a tabular clone of the expert
   500 test episodes from the expert's starts
   policy                        goal      return     steps       unseen
   the expert                    100%      -0.330      14.6           0%
   clone of 1 (18 cells)         100%     -11.097      55.9          74%
   clone of 3 (28 cells)         100%      -1.876      19.0          26%
   clone of 10 (31 cells)        100%      -1.472      18.0          20%
   clone of 30 (35 cells)        100%      -0.949      16.2          11%
   clone of 100 (42 cells)       100%      -0.653      15.1           5%
   unseen: the share of the steps taken in cells the expert never acted in

   the same, from starts the expert never used (the clone of 100)
   the expert                    100%      -0.227      15.4           0%
   clone of 100                  100%      -2.631      21.4          47%

2. CartPole: a network cloned from a scripted expert
   100 test episodes of at most 500 steps, 25% of the actions replaced by a random push
   policy                                 pairs    mean length
   the expert                                            486.2
   clone of 1 episodes                      500          462.0
   clone of 5 episodes                     2500          492.2
   clone of 20 episodes                   10000          486.2

   DAgger, from the clone of 1 episode: each round plays the clone for 2 episodes
   and adds the expert's actions in the states it reached
   after round 1                           1500          486.2
   after round 2                           2500          481.2
   after round 3                           3500          491.2
   after round 4                           4500          486.7

   wrote clone_3.csv, expert_new_starts.csv, clone_100_new_starts.csv,
   feature_grid_map.txt and feature_grid_new_starts.txt
@endcode

The clones of 5 and 20 episodes, and DAgger after round 1, are within a few steps of the expert
either way: with random pushes, 100 episodes do not tell them apart.

## The code

\include behaviour_cloning/behaviour_cloning.cpp
