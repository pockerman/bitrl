\page bitrl_example_expert_demonstrations An expert and its demonstrations

Inverse reinforcement learning starts from demonstrations: episodes of an expert, and nothing
else, no reward. This example makes the ground the inverse RL examples stand on. It builds a grid
of terrain with a known reward, finds the expert that reward makes, records its demonstrations and
saves them, and shows what the demonstrations say about the reward: how often the expert enters
each kind of terrain. Then it trains a policy on another reward, and shows that the same goal with
other weights is another way there.

![Left, the expert keeps to the roads, around the water and the grass. Right, a policy whose reward only wants the goal goes straight through both.](expert_demonstrations.gif)

## What you need

Nothing beyond bitrl. The grid is \ref bitrl::envs::irl::FeatureGridWorld "FeatureGridWorld", the
expert comes from \ref bitrl::rl::algos::dp::ValueIteration "ValueIteration", and the
demonstrations are \ref bitrl::rl::irl::Demonstrations "Demonstrations".

## The grid

@code
S.....gggg
.gggg.gggg
.gwwg.....
.gwwg.www.
.gggg.www.
......ggg.
ggggwwwg..
S..g....gG
@endcode

Every cell is road (`.`), grass (`g`), water (`w`) or the goal (`G`); the two starts (`S`) are
road. An episode starts on one of them, drawn at random, and ends at the goal. The agent moves
north, east, south or west, and one move in ten slips to a side.

A cell has four *features*, one-hot: road, grass, water and goal. The reward of a step is the
reward of the cell it enters, and it is linear in that cell's features,

\f[
R(s') = w^\top \phi(s'), \qquad w = (-0.05,\ -0.3,\ -1,\ +1)
\f]

for road, grass, water and the goal. A reward made of features is what most inverse RL methods
look for: they learn the four weights, not a number for each of the 80 cells.

## The expert

The dynamics of the grid are known, so value iteration finds the best policy of the true reward
directly. \ref bitrl::envs::irl::FeatureGridWorld::p "p(s, a)" gives the outcomes of every action,
as value iteration reads them:

@code{.cpp}
typedef FeatureGridWorld<8, 10> Grid;
Grid env;
env.make("v0", {{"map", std::any(MAP)}, {"slip", std::any(0.1)}}, {});

ValueIterationConfig config;
config.gamma = 0.95;
ValueIteration<Grid> solver(config);
// ... sweeps until it converges, then
const auto policy = solver.build_policy(env);
@endcode

The expert goes to the goal by the roads, around the water, and through grass only where the
detour would cost more.

## Its demonstrations

\ref bitrl::rl::irl::record_demonstrations "record_demonstrations" plays any policy, a callable
from the state to the action, and keeps every episode: the states, the actions and the rewards.
Episode \f$i\f$ starts with `env.reset(first_seed + i)`, so the same seeds give the same episodes.

@code{.cpp}
const auto demonstrations =
    record_demonstrations(env, [&](uint_t s) { return policy.on_state(s); }, 50);
demonstrations.save_csv("expert_demonstrations.csv");
const auto read_back = Demonstrations<uint_t, uint_t>::load_csv("expert_demonstrations.csv");
@endcode

The file has a row a state. The last row of an episode holds the state it ended in, with no
action and no reward:

@code
episode,step,state,action,reward
0,0,0,1,-0.050000000000000003
0,1,0,1,-0.050000000000000003
0,2,1,1,-0.050000000000000003
...
0,21,79,,
@endcode

Numbers are written with all their digits, so a file read back gives the demonstrations exactly.
States that are vectors, CartPole's for one, get a column for each component: `state_0`,
`state_1` and so on.

An inverse RL method does not read the rewards; they are kept to compare the expert with what is
learned.

## What the demonstrations say about the reward

The *feature expectations* of demonstrations are the features of the cells the episodes enter,
summed with discount \f$\gamma\f$ and averaged over the episodes:

\f[
\hat\mu_E = \frac{1}{m} \sum_{i=1}^{m} \sum_{t=0}^{T_i - 1} \gamma^t \phi(s^i_{t+1}).
\f]

With one-hot features and \f$\gamma = 1\f$ they are simply how often an episode enters each kind of
terrain. They hold everything a linear reward can see of a policy: the return of a linear reward is
\f$w^\top \hat\mu_E\f$, whatever the weights are. Matching them is the idea under most of inverse RL:
a policy with the expert's feature expectations collects the expert's return under every linear
reward, the unknown true one included.

\ref bitrl::rl::irl::feature_expectations "feature_expectations" computes them. In the table, the
true weights times the counts give the mean return exactly. The expert spends its steps on road; a
policy that moves at random wanders for 250 steps and reaches the goal half the time.

## Another reward

What if the agent only wanted the goal? \ref bitrl::envs::irl::LearnedReward "LearnedReward" wraps
an environment and replaces its reward, in its steps and in its dynamics, so value iteration
solves the new reward instead of the true one:

@code{.cpp}
LinearReward goal_only(w);          // 0 for road, grass and water, +1 for the goal
const auto &features = env.features();
LearnedReward wants_the_goal(env, [&](uint_t s_next) { return goal_only(features.row(s_next)); });
ValueIteration<decltype(wants_the_goal)> solver(config);
@endcode

The reward is held by reference here, so changing the weights of `goal_only` changes what the
wrapper gives: that is how a learned reward is trained on, again and again, as it is learned.

With the discount, the policy that only wants the goal takes the shortest way, straight through
grass and water, as on the right of the GIF. It is barely faster, and the true reward says what it
costs: a return of -1.575 against the expert's -0.178. The same goal with other weights is another
way there. Inverse RL looks for weights under which the expert's way is the best one, from the
demonstrations alone; the next examples do that.

## Running the example

@code{.sh}
./expert_demonstrations [--demonstrations 50] [--slip 0.1]
python examples/tools/feature_grid_gif.py feature_grid_map.txt \
    --demonstrations expert_demonstrations.csv --title "the expert: true reward" \
    --demonstrations goal_only_demonstrations.csv --title "a reward for the goal only" \
    --episodes 0,1,8,2 --out expert_demonstrations.gif
@endcode

It takes half a second. The GIF plays the episodes that start at the top left, where the two
policies part, and one from the bottom left, where they agree.

## Output

@code
1. The grid: . road, g grass, w water, S a start, G the goal
    S.....gggg
    .gggg.gggg
    .gwwg.....
    .gwwg.www.
    .gggg.www.
    ......ggg.
    ggggwwwg..
    S..g....gG
   the reward of entering a cell: road -0.05, grass -0.30, water -1.00, goal +1.00
   a move slips to a side with probability 0.10; episodes of at most 320 steps

2. The expert: value iteration on the true reward, discount 0.95
    S> .> .> .> .> .v g< gv gv gv
    .^ g^ g^ g^ g> .v gv gv gv gv
    .^ g< w^ w> g> .> .> .> .> .v
    .^ g< wv w> g> .^ w^ w^ w> .v
    .^ gv gv gv g> .^ w< wv w> .v
    .> .> .> .> .> .^ g> gv gv .v
    gv gv gv gv wv wv w> g> .> .v
    S> .> .> g> .> .> .> .> g> G

3. 50 demonstrations of the expert
   656 steps in all, 13.1 an episode; 50 of 50 reach the goal
   saved to expert_demonstrations.csv and read back: the same

4. Feature counts: the cells of each terrain entered in an episode, on average
   policy                    road   grass   water    goal     w . mu       return
   the expert               10.28    1.68    0.16    1.00     -0.178       -0.178
   moves at random         118.38   93.46   37.66    0.52    -71.097      -71.097
   only wants the goal       7.06    3.54    1.16    1.00     -1.575       -1.575

5. The policy that only wants the goal, reward goal +1 and nothing else
    S> .> .> .> .> .> g> g> gv gv
    .v g> g> g> g> .> g> gv gv gv
    .v gv w> w> g> .> .v .v .v .v
    .v gv w> w> g> .> wv wv wv .v
    .v g> g> g> g> .> w> wv wv .v
    .> .> .> .> .> .> g> g> gv .v
    g> g> g> g> w> w> w> g> .> .v
    S> .> .> g> .> .> .> .> g> G
   12.8 steps an episode against the expert's 13.1, and a true return of -1.575 against -0.178
   the same goal, another reward: the weights decide the way. Inverse RL finds
   them from the demonstrations alone.

   wrote expert_demonstrations.csv, goal_only_demonstrations.csv and feature_grid_map.txt
@endcode

Each cell of a policy is its terrain and the way the policy goes from it.

## The code

\include expert_demonstrations/expert_demonstrations.cpp
