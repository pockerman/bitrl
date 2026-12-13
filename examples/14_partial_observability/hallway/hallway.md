\page bitrl_example_hallway Planning with a belief: QMDP and point-based value iteration

In \ref bitrl_example_tiger the agent kept a belief, the probability of every state, and opened
a door when the belief passed a threshold found by trying six. With the model of the
environment, a solver can find the best action for every belief without trying. This example
runs two solvers, QMDP and point-based value iteration, PBVI, on the tiger and on the hallway, a
maze in which the agent sees only, and not always rightly, the walls around it.

![The same start for both. After a move that failed, each agent believes it is at one of the two T-junctions of the top corridor, half and half. QMDP goes east, then south when it is 59% sure, and is right. PBVI goes south at once, which is right from either junction: from one it leads to the goal, from the other into a dead end that tells the agent where it is](hallway.gif)

## What you need

Nothing beyond bitrl. The environments are \ref bitrl::envs::pomdp::Tiger "Tiger" and
\ref bitrl::envs::pomdp::Hallway "Hallway", and the solvers
\ref bitrl::rl::algos::pomdp::qmdp "qmdp()" and \ref bitrl::rl::algos::pomdp::pbvi "pbvi()",
in `bitrl/rl/algorithms/pomdp`.

## The value of a belief

In a POMDP the agent cannot see the state, but it can keep the belief \f$b\f$, and the belief is
all it needs: the best action depends on the belief alone. So a POMDP is a Markov decision
process whose states are beliefs, and it has a value \f$V(b)\f$, the return the agent can expect
from \f$b\f$ if it acts as well as it can.

There are infinitely many beliefs, but \f$V\f$ has a shape that helps: it is the largest of a set
of linear functions of the belief, *alpha vectors*,

\f[
V(b) = \max_{\alpha} \sum_s \alpha(s)\, b(s),
\f]

and each vector stands for a plan, so it comes with the action that starts it. An
\ref bitrl::rl::algos::pomdp::AlphaVectorPolicy "AlphaVectorPolicy" holds the vectors: its value
at a belief is the largest of them there, and its action that of the vector that gives it.

@code{.cpp}
using namespace bitrl::rl::algos::pomdp;

Hallway env;
env.make("v0", {}, {});
const auto q = qmdp(env.model());            // an upper bound, in no time
const auto p = pbvi(env.model());            // a lower bound, from beliefs it can reach

DiscreteBelief belief(env.model());          // Bayes' rule, from the model
auto step = env.reset(seed);
belief.start(step.observation());
while (!step.done())
{
    const auto a = p.policy.action(belief.probabilities());
    step = env.step(a);
    belief.update(a, step.observation());
}
@endcode

## QMDP

QMDP, from Littman, Cassandra and Kaelbling (ICML 1995), solves the problem as if the agent saw
the state: value iteration gives \f$Q(s, a)\f$, and the agent takes the action with the largest
\f$\sum_s b(s)\, Q(s, a)\f$. There is one alpha vector for each action, \f$Q(\cdot, a)\f$.

That is as fast as value iteration on the states, and it is an upper bound on the value, since
it counts on knowing the state from the next step on. For the same reason it never takes an
action only to find out where it is: in QMDP's view the agent will know anyway.

## Point-based value iteration

PBVI, from Pineau, Gordon and Thrun (IJCAI 2003), finds the value at a set of beliefs the agent
can reach, and keeps an alpha vector for each: its value there, and its slope. A *backup* at a
belief \f$b\f$ looks one step ahead: for each action, and for each observation that can follow,
the best of the vectors at the belief that follows; the best action's sum of reward and
discounted future is the new vector of \f$b\f$. The set of beliefs grows by simulation: from each
belief, a random action, state, next state and observation give a belief that can follow, and
the one farthest from the set joins it. Every round backs up all the beliefs, then grows the set.

The vectors start from a lower bound on the value, the worst reward for ever, and a backup keeps
them one, so PBVI's value of every belief is a lower bound. Between QMDP and PBVI, the optimal
value is bracketed.

## Running the example

@code{.sh}
./hallway [--episodes 2000] [--expansions 5]
python examples/tools/hallway_gif.py hallway.csv --agent qmdp --title QMDP \
    --agent pbvi --title PBVI --out hallway.gif
@endcode

## Output

@code
1. The tiger
   QMDP: 3 vectors, in 0.000 s; PBVI: 5 vectors from 13 beliefs, in 0.001 s
   the value of the uniform belief: QMDP 189.00, PBVI 19.37; the optimum is 19.37
   the action at the belief that the tiger is left:
      belief    QMDP          PBVI
        0.50    listen        listen      
        0.85    listen        listen      
        0.89    listen        listen      
        0.91    open right    listen      
        0.97    open right    open right  
   mean return of 2000 episodes of 100 steps: QMDP 19.4 +- 0.6, PBVI 19.4 +- 0.6

2. The hallway
      #########
      #.......#
      #.#.#.#.#
      #.#.#G#.#
      #########
   15 states, 4 actions, 17 observations; moves succeed 90% of the time, each wall sensor is wrong 10%
   QMDP: 4 vectors, in 0.000 s; PBVI: 254 vectors from 269 beliefs, in 2.11 s
   the value of the start: QMDP 0.791, an upper bound; PBVI 0.719, a lower bound
   PBVI's value of the initial belief, before the first observation, round by round:
      0.610 0.651 0.682 0.694 0.696

3. 2000 episodes of at most 100 steps, from the same starts
   agent                      reached the goal   mean steps   mean return
   moves at random                      45.7%         42.1   0.131 +- 0.006
   QMDP                                100.0%          8.0   0.710 +- 0.003
   PBVI                                100.0%          7.6   0.726 +- 0.003
   sees where it is                    100.0%          5.1   0.815 +- 0.002
   the first episode of each is in hallway.csv
@endcode

## The tiger

PBVI's value of the uniform belief is 19.37, the optimum: value iteration on a fine grid of the
tiger's beliefs, which are a single number, the probability that the tiger is left, gives the
same. QMDP's is 189, the value of an agent that would know where the tiger is from the next step
on.

Their policies differ: at a belief of 0.91 QMDP opens a door and PBVI listens. Yet
both return 19.4 over the same 2000 episodes. The agent never has such a belief: it starts at
0.5, and one listen takes it to 0.85 or 0.15, two to 0.97 or 0.03. Where it can be, the two
policies agree, and both open after hearing the tiger twice more on one side, the threshold
that was best in \ref bitrl_example_tiger.

## The hallway

The agent starts in any of the 14 free cells and does not know which. What it senses at first,
the walls around it, is wrong in some direction a third of the time, and many cells look alike:
the four cells of the north-south corridors, the three dead ends, and the two T-junctions of the
top corridor.

An agent that moves at random reaches the goal in fewer than half of the episodes, within the
100 steps. An agent that sees where it is goes straight there, in 5.1 steps on average, the
moves that fail included. Both solvers reach the goal every time. PBVI does it in 7.6 steps,
QMDP in 8.0, and the difference in return, 0.726 against 0.710, is almost four times its
standard error.

The bounds bracket what happens. The optimal value of the start lies between PBVI's 0.719 and
QMDP's 0.791, and the return PBVI's policy gets, 0.726, is in between. The agent that sees
where it is gets 0.815, about 0.02 more than even QMDP's bound: that is the least that not seeing
costs.

The GIF shows where the two differ. Both start at the west T-junction, and the first move east
fails. Both then believe, half and half, that they are at one of the T-junctions, the cell above
the goal or the cell two to its west. QMDP picks the action that would be best if it knew which,
on average: east, then south when it is 59% sure, a gamble that pays off this time. PBVI goes
south at once. From the junction above the goal, south leads to the goal; from the other, into a
dead end, which the agent senses and so learns where it is. It walks back and on to the goal, in
nine steps against QMDP's five, but it never has to guess. On average, over 2000 starts, that
caution is worth it.

## Things to try

1. Set the sensor noise to 0, `{"sensor_noise", real_t(0.0)}`. How close do QMDP and PBVI come to
   the agent that sees where it is?
2. Make a map of your own, with `{"map", std::vector<std::string>{...}}`, in which QMDP fails:
   one where the agent must go out of its way to find out where it is.
3. Run more rounds of PBVI, `--expansions 8`. How much do the bounds move, and how much does
   the time grow?

## The code

\include hallway.cpp
