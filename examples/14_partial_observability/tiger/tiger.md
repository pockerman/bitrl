\page bitrl_example_tiger The tiger problem: acting on a belief

Behind one of two doors is a tiger, behind the other a treasure. The agent does not know which.
It can open a door, or listen: listening costs a little, and tells it where the tiger is, though
not for sure. How long should it listen before it opens a door?

The tiger problem, from Kaelbling, Littman and Cassandra, "Planning and acting in partially
observable stochastic domains" (Artificial Intelligence 101, 1998), is the smallest problem in
which an agent has to act to find out what it cannot see. This example keeps a *belief*, the
probability that the tiger is behind the left door, updates it with Bayes' rule after every step,
and opens a door when the belief is sure enough. It tries six ways of being sure enough.

![The agent listens until it has heard the tiger on one side twice more than on the other, then opens the other door: 7 doors in 30 steps, none of them the tiger's](tiger.gif)

## What you need

Nothing beyond bitrl. The environment is \ref bitrl::envs::pomdp::Tiger "Tiger", and the agent is
twenty lines of the example.

## The problem

- Listening costs 1. The agent hears the tiger behind the door it is behind with probability 0.85,
  and behind the other one otherwise.
- Opening the door of the treasure gives 10, opening the door of the tiger costs 100. Either way
  the tiger is put behind a door at random again, and the agent goes on.
- The rewards are discounted by 0.95 a step, and an episode lasts 100 steps.

The agent sees what it hears, never where the tiger is. One listen is wrong 15 times in 100, and
opening the tiger's door costs ten times what the treasure gives, so a door opened after one listen
is a bad bet: \f$0.85 \times 10 - 0.15 \times 100 = -6.5\f$.

## The belief

The *belief* \f$b(s)\f$ is the probability the agent gives to each state \f$s\f$, here to the tiger
being left and to it being right. It starts at what the agent knows before it sees anything, and
after the agent takes action \f$a\f$ and sees \f$o\f$, Bayes' rule gives the next one:

\f[
b'(s') = \frac{P(o \mid a, s') \sum_s P(s' \mid s, a)\, b(s)}{P(o \mid a, b)}
\f]

The sum moves the belief with the process: after a door is opened, the tiger can be anywhere, and
the belief goes back to one half. The factor \f$P(o \mid a, s')\f$ weighs each state by how well it
explains what the agent saw. The denominator makes the belief sum to 1.

The belief is all the agent needs to remember: everything it has done and seen tells it no more
about the tiger than \f$b\f$ does. A problem in which the agent cannot see the state is a problem in
which it can see the belief, and the best action depends on the belief alone.

The update needs a model of the environment: \f$P(s' \mid s, a)\f$ and \f$P(o \mid a, s')\f$. Tiger
gives its own, a \ref bitrl::envs::pomdp::DiscretePOMDPModel "DiscretePOMDPModel":

@code{.cpp}
// b'(s') is proportional to P(o | a, s') * sum over s of P(s' | s, a) b(s)
std::vector<real_t> update(const DiscretePOMDPModel &m, const std::vector<real_t> &b, uint_t a, uint_t o)
{
    std::vector<real_t> next(m.n_states(), 0.0);
    real_t total = 0.0;
    for (uint_t s_next = 0; s_next < m.n_states(); ++s_next)
    {
        real_t predicted = 0.0;
        for (uint_t s = 0; s < m.n_states(); ++s)
            predicted += m.transition(s, a, s_next) * b[s];
        next[s_next] = m.observation(a, s_next, o) * predicted;
        total += next[s_next];
    }
    for (auto &p : next)
        p /= total;
    return next;
}
@endcode

A hear on the left and a hear on the right cancel out, so between two doors the belief depends
only on \f$k\f$, how many more times the agent heard the tiger on the left than on the right:

\f[
b(\text{left}) = \frac{0.85^k}{0.85^k + 0.15^k}
\f]

## Environments with a model

Tiger is one of three environments in `bitrl/envs/pomdp` that run a model and give it:

- \ref bitrl::envs::pomdp::Tiger "Tiger", this example.
- \ref bitrl::envs::pomdp::TMaze "TMaze", a corridor with a sign at its start that the agent must
  remember to its end, \ref bitrl_example_t_maze.
- \ref bitrl::envs::pomdp::Hallway "Hallway", a maze in which the agent sees, with noise, only the
  walls around it, and must work out where it is from how they change as it moves. The map is
  given as rows of text.

Each is a \ref bitrl::envs::pomdp::DiscretePOMDPEnv "DiscretePOMDPEnv": the observation is an
integer and the hidden state is an integer, and `model()` gives \f$P(s' \mid s, a)\f$,
\f$P(o \mid a, s')\f$, the rewards, the initial belief and the terminal states.

@code{.cpp}
using namespace bitrl::envs::pomdp;

Tiger env;
env.make("v0", {{"listen_accuracy", real_t(0.85)}, {"max_steps", uint_t(100)}}, {});
auto step = env.reset(7);    // the same seed, the same episode
step.observation();          // Tiger::NOTHING at the start
env.hidden_state();          // Tiger::TIGER_LEFT or Tiger::TIGER_RIGHT: the agent does not see it

const auto &m = env.model();
m.observation(Tiger::LISTEN, Tiger::TIGER_LEFT, Tiger::HEAR_LEFT);   // 0.85
m.expected_reward(Tiger::TIGER_LEFT, Tiger::OPEN_LEFT);              // -100
@endcode

To make a POMDP of your own, fill a `DiscretePOMDPModel` in the make() of a class derived from
`DiscretePOMDPEnv` and hand it to `make_()`; `validate()` checks that its probabilities sum to 1.
An environment can be copied, and `set_hidden_state()` puts it in any state, so a planner can try
actions from a state it believes possible. \ref bitrl::envs::pomdp::OneHotObservation
"OneHotObservation" turns the observation into a vector for a network.

## Running the example

@code{.sh}
./tiger [--episodes 2000]
python examples/tools/tiger_gif.py tiger.csv --out tiger.gif
@endcode

## Output

@code
1. The model
   listening costs 1, the treasure gives 10, the tiger costs 100
   P(hear left | tiger left) = 0.85, P(hear left | tiger right) = 0.15
   discount 0.95, episodes of 100 steps

2. The belief that the tiger is left, after hearing it left k more times than right
   k = 0: 0.5000
   k = 1: 0.8500
   k = 2: 0.9698
   k = 3: 0.9945
   k = 4: 0.9990

3. Open a door when the belief is at least ..., 2000 episodes
   sure at least   listens first   mean return     doors   the tiger's
             0.5               0   -899.2 +-  4.0   100.0    50.1%
             0.8          1 more    -76.3 +-  1.9    50.0    15.2%
            0.95          2 more     19.4 +-  0.6    26.8     3.0%
            0.99          3 more     16.1 +-  0.3    18.8     0.5%
           0.999          4 more      8.3 +-  0.1    14.5     0.1%
           never        for ever    -19.9 +-  0.0     0.0     0.0%
   seeing the tiger:                 198.8
   the first episode at 0.95 is in tiger.csv

4. The first steps of it
   t =  0  tiger left   belief left 0.500  listen      hear left      -1
   t =  1  tiger left   belief left 0.850  listen      hear left      -1
   t =  2  tiger left   belief left 0.970  open right  nothing       +10
   t =  3  tiger right  belief left 0.500  listen      hear right     -1
   t =  4  tiger right  belief left 0.150  listen      hear right     -1
   t =  5  tiger right  belief left 0.030  open left   nothing       +10
   t =  6  tiger right  belief left 0.500  listen      hear right     -1
   t =  7  tiger right  belief left 0.150  listen      hear right     -1
   t =  8  tiger right  belief left 0.030  open left   nothing       +10
   t =  9  tiger right  belief left 0.500  listen      hear right     -1
   t = 10  tiger right  belief left 0.150  listen      hear left      -1
   t = 11  tiger right  belief left 0.500  listen      hear left      -1
@endcode

The mean return is the discounted sum of the rewards of an episode, over 2000 episodes, with its
standard error. Every row plays the episodes of the same 2000 seeds.

Opening a door at once is a coin toss with a tiger on one side: half the doors are the tiger's,
and the return is -899. Opening after one listen, at a belief of 0.85, still loses, as the bet
above said: 15% of the doors are the tiger's. Listening for ever never meets the tiger and never
finds the treasure: -1 a step, -19.9.

The best of the six opens when the agent has heard the tiger on one side twice more than on the
other, at a belief of 0.97: a return of 19.4, with 3% of the doors the tiger's, which is
\f$1 - 0.97\f$. Waiting for a third or a fourth more makes the doors safer, 0.5% and 0.1% the
tiger's, but each listen costs, and a door opened later is worth less after the discount: the
return falls to 16.1 and 8.3.

At t = 10 the agent hears the tiger on the left, where it is not, and its belief goes back to
one half: the sound cancels the one before, as the formula for \f$k\f$ says. At t = 11 it hears it
on the left again, and goes on listening. An agent
that saw the tiger would open the door of the treasure every step, for 198.8: that is what not
seeing it costs.

## What comes next

The threshold here was found by trying six. With the model, a solver can find the best action for
every belief without trying: that is what POMDP solvers such as QMDP and point-based value
iteration do, \ref bitrl_example_hallway, for the tiger and for larger problems such as the
hallway.

## Things to try

1. Make the agent's ears worse, `{"listen_accuracy", real_t(0.7)}`. How many more hears does the
   best threshold need then?
2. Raise the cost of the tiger to 1000. Which threshold is best now?
3. Keep the belief, but open the door when the expected reward of opening it,
   \f$10\, b(\text{treasure}) - 100\, b(\text{tiger})\f$, is above some value. Which value is best,
   and is it the same rule?

## The code

\include tiger.cpp
