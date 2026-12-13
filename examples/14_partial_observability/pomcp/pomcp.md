\page bitrl_example_pomcp Planning by simulation: POMCP

In \ref bitrl_example_hallway, QMDP and point-based value iteration (PBVI) planned with the model
of the environment: every probability of every move and of every observation. Many problems have
no such model, only a simulator, or a model too large to plan over. POMCP, partially observable
Monte Carlo planning, needs only the simulator. It keeps its belief as a set of states the process
may be in, and at every step it searches, by simulation, a tree of what may happen next. This
example runs it on the tiger and on the hallway, and compares it with PBVI.

![The same start for both. PBVI keeps its belief with Bayes' rule from the model; POMCP keeps 1000 particles, states the process may be in, and its belief, the share of particles in each cell, follows PBVI's closely. At step 3 POMCP goes east, where PBVI goes north, into a dead end, and it reaches the goal two steps later](pomcp.gif)

## What you need

Nothing beyond bitrl. The solver is
\ref bitrl::rl::algos::pomdp::POMCP "POMCP", in `bitrl/rl/algorithms/pomdp/pomcp.h`, and the
environments are \ref bitrl::envs::pomdp::Tiger "Tiger" and
\ref bitrl::envs::pomdp::Hallway "Hallway".

## A belief of particles

A belief over 15 cells is 15 numbers, but the belief over the poses of a robot, or over the cards
in the other players' hands, cannot be written down, and Bayes' rule needs the probabilities of
the model. POMCP keeps instead a few hundred or thousand *particles*, states drawn from the
belief.

- At the start, it starts copies of the environment from different seeds and keeps the states of
  those whose first observation is the one the agent saw.
- After the agent takes action \f$a\f$ and sees \f$o\f$, it puts the simulator in each of a sample
  of the particles, takes \f$a\f$, and keeps the states that give \f$o\f$.

That is Bayes' rule by rejection: a state is kept as often as it is likely, without a probability
being written anywhere. All POMCP asks of the environment is that it can be copied, started from a
seed, and put in a state, `reset(seed)` and `set_hidden_state(s)`; the environments of
`bitrl/envs/pomdp` can.

## The search

POMCP, from Silver and Veness (NIPS 2010), is the Monte Carlo tree search of
\ref bitrl_example_mcts_line_following "the line following robot" over *histories*. Its tree
branches on the actions the agent may take, and then on the observations that may follow. Each
simulation draws a particle, puts the simulator in it, and walks down the tree:

- at a node it has seen, it takes the action with the largest upper confidence bound,
  \f$Q(h, a) + c \sqrt{\ln N(h) / N(h, a)}\f$, and follows the observation the simulator returns;
- at a node it has not seen, it adds it, and estimates its value with a *rollout*: a policy that
  plays on to the end or to `max_depth` steps;
- on the way back, every action it took scores the discounted return that followed, and every
  node keeps the state the simulation was in there: a particle of the belief of that history.

After the simulations the agent takes the action with the largest mean return. When it then
sees the observation, the node of the new history becomes the root, with its particles and its
statistics, and the search goes on from there.

@code{.cpp}
using namespace bitrl::rl::algos::pomdp;

Hallway env;
env.make("v0", {}, {});

POMCPConfig config;
config.n_simulations = 1000;
config.exploration = 1.0;                    // c, in the units of the returns
config.gamma = env.model().discount();

POMCP<Hallway> pomcp(config);                // random rollouts, by default
auto step = env.reset(seed);
pomcp.start(env, step.observation());        // the simulator is a copy of env
while (!step.done())
{
    const auto a = pomcp.plan();
    step = env.step(a);
    if (!step.done())
    {
        pomcp.update(a, step.observation());
    }
}
@endcode

Only `start()` reads the environment, to copy it. The simulator never shows POMCP the state the
real environment is in: every simulation starts from a particle.

## Running the example

@code{.sh}
./pomcp [--episodes 100] [--simulations 1000]
python examples/tools/hallway_gif.py pomcp.csv --agent pbvi --title "PBVI, with the model" \
    --agent pomcp --title "POMCP, 1000 simulations" --out pomcp.gif
@endcode

It runs for a few minutes: POMCP plans at every step of every episode.

## Output

@code
1. The tiger: 100 episodes of 30 steps, POMCP with 1000 simulations a step
   agent                                 mean return     time
   PBVI, with the model                 16.88 +- 2.54    0.0 s
   POMCP, random rollout               -49.16 +- 6.94   21.9 s
   POMCP, listening rollout             10.38 +- 2.79   19.9 s

2. The hallway: 100 episodes of at most 100 steps
   agent                            reached the goal   mean steps   mean return      time
   QMDP, with the model                100.0%          7.7   0.720 +- 0.011    0.0 s
   PBVI, with the model                100.0%          7.3   0.735 +- 0.012    0.0 s
   POMCP, 100 simulations              100.0%         12.1   0.601 +- 0.019   13.5 s
   POMCP, 333 simulations              100.0%          9.7   0.659 +- 0.015   12.6 s
   POMCP, 1000 simulations             100.0%          8.3   0.703 +- 0.015   15.0 s
   the first episode of PBVI and of POMCP, with 1000 simulations, is in pomcp.csv
@endcode

## The tiger: the rollout decides

The episodes of the tiger are cut to 30 steps here, so that POMCP can play a hundred of them in
the time. PBVI, with the model, gets 16.9 on average.

POMCP with random rollouts loses, -49 on average. A random rollout opens a door two times in three,
at a cost of 45 on average, so every leaf of the tree is worth a few hundred below zero, give or
take a few hundred. Against that noise the difference that matters at the root, a cost of 1 to
listen against 45 to open a door blind, cannot be seen.

POMCP with a rollout that always listens gets 10.4. The rollout knows nothing about where
the tiger is, but it no longer throws the agent's money away, and the tree can tell the actions
apart. Whether it falls short of PBVI these episodes cannot tell: the difference, 6.5, is less
than twice its standard error. It can fall short. Once opening a door looks bad, after a few
unlucky simulations, the upper confidence bound seldom tries it again, and POMCP may listen once
more than it needs to. Even at a belief of 0.994, after hearing the tiger three times on one
side, opening is only a little better than listening once more, and whether POMCP opens there
depends on the seed.

The rollout policy is where knowledge of a problem goes into POMCP: Silver and Veness gave theirs
preferred actions for each problem. It is called as `policy(env, generator)`, with the simulator
and a random generator, and returns an action.

## The hallway: closer with more simulations

In the hallway random rollouts do no harm: a random walk reaches the goal or does not, and the
returns, between 0 and 1, are on the scale of the exploration \f$c = 1\f$. POMCP reaches the goal in
every episode, and the more it simulates, the closer it comes to the planners with the model:

| agent | reached the goal | mean steps | mean return |
|---|---|---|---|
| QMDP, with the model | 100% | 7.7 | 0.720 ± 0.011 |
| PBVI, with the model | 100% | 7.3 | 0.735 ± 0.012 |
| POMCP, 100 simulations | 100% | 12.1 | 0.601 ± 0.019 |
| POMCP, 333 simulations | 100% | 9.7 | 0.659 ± 0.015 |
| POMCP, 1000 simulations | 100% | 8.3 | 0.703 ± 0.015 |

At 100 simulations POMCP wanders, 12 steps to the goal against PBVI's 7. At 1000 it is within
0.032 of PBVI, less than twice the standard error of the difference: on these 100 episodes, about
as good.

The time is that of all the episodes, and most of it, at 100 simulations, goes into the belief,
not the search: after every step `update()` tops the particles up to 1000, by trying states from
the old belief until enough give the observation the agent saw.

The GIF shows the first episode. Up to step 3 the two agents do the same and see the same, and their beliefs, PBVI's from Bayes' rule and POMCP's from 1000 particles, never differ
by more than 0.04 of the probability: rejection gives Bayes' rule without its numbers. The agents
agree until step 3,
when POMCP goes east and PBVI north; POMCP finds itself in a dead end and reaches the goal two
steps later than PBVI.

## Things to try

1. Run the tiger with 4000 simulations, `--simulations 4000`. Does POMCP with the listening rollout
   come closer to PBVI? Does the random rollout ever recover?
2. Set the exploration of the hallway to 0.1, then to 10. With too little, POMCP keeps to the
   actions its first simulations liked; with too much, it spends its simulations on moves it
   already knows are bad.
3. Make `n_particles` small, 50, and see how often `update()` throws because no particle agrees
   with what the agent saw.

## The code

\include pomcp.cpp
