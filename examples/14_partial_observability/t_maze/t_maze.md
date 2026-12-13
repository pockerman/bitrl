\page bitrl_example_t_maze The T-maze: how far back an agent must remember

An agent walks down a corridor. At its start a sign says whether the goal is north or south of the
junction at its end. In the corridor every place looks the same, and the junction does not say
which way to go either. An agent that acts on what it sees now reaches the junction knowing
nothing, and guesses. To be right every time it must carry the sign the length of the corridor.

The T-maze is from Bakker, "Reinforcement learning with long short-term memory" (NeurIPS 2001),
where it tests how long a gap a recurrent network can learn to bridge. Here it tests the simplest
memory, the last \f$k\f$ observations: evolution strategies learn a policy for three values of
\f$k\f$, and only the one that reaches back to the sign from the junction finds the goal both ways.

![Three policies at the junction, after ten steps east. The cells of the observations each sees are blue: the last one, the last 10, which no longer hold the sign, and the last 11, which do](t_maze.gif)

## What you need

Nothing beyond bitrl. The environment is \ref bitrl::envs::pomdp::TMaze "TMaze", and the policies
are \ref bitrl::rl::algos::es::MLPPolicy "MLPPolicy" networks, learned by the
\ref bitrl::rl::algos::es::EvolutionStrategy "EvolutionStrategy" of
\ref bitrl_example_masked_cart_pole, without libtorch.

## The maze

- The corridor is 10 steps long, from the sign to the junction.
- The agent moves north, east, south or west. At the sign it sees `CUE_NORTH` or `CUE_SOUTH`, in
  the corridor `CORRIDOR`, and at the junction `JUNCTION`.
- At the junction, north or south ends the episode: the goal gives 4, the other end -0.1. A move
  into a wall costs 0.1 and leaves the agent where it was.
- The goal is north or south with the same probability.

The policy is given the observations one-hot, four numbers with a 1 at the one seen, and the last
\f$k\f$ of them, the oldest first:

@code{.cpp}
using namespace bitrl::envs::pomdp;

typedef ObservationHistory<OneHotObservation<TMaze>> Window;

Window env(OneHotObservation<TMaze>(TMaze()), 11);   // the last 11 observations, 44 numbers
env.make("v0", {{"length", uint_t(10)}, {"max_steps", uint_t(30)}}, {});
auto step = env.reset(3);
env.env().env().goal_is_north(env.hidden_state());   // where the goal is: the policy does not see it
@endcode

\ref bitrl::envs::pomdp::OneHotObservation "OneHotObservation" turns the integer observation of
the maze into the vector a network takes, and
\ref bitrl::envs::pomdp::ObservationHistory "ObservationHistory" keeps the last \f$k\f$.

## The experiment

Apart from where the goal is, the maze is the same in every episode, and so is a policy's walk
through it. So there are two episodes, one with the goal north and one with it south, and the
fitness of a policy is the return of the two, at most 8. Each policy is a network with one layer
of 16 tanh units, and takes the action of its largest output. The evolution strategy plays 64
pairs of episodes a generation, for 300 generations, for each of three windows:

- \f$k = 1\f$: the observation now.
- \f$k = 10\f$: at the junction, after ten steps east, the window holds the nine corridor cells and
  the junction. The sign has just left it.
- \f$k = 11\f$: at the junction, the window still holds the sign, if the agent walked straight
  there.

## Running the example

@code{.sh}
./t_maze [--generations 300]
python examples/tools/t_maze_gif.py t_maze.csv --out t_maze.gif
@endcode

## Output

@code
1. Learning the T-maze, a corridor of 10 steps, 300 generations of 64 pairs of episodes, from
   the last  1 observations:   4 inputs,  148 parameters
      generation    0: mean -5.50, best  1.00
      generation  100: mean  3.90, best  3.90
      generation  200: mean  3.79, best  3.90
      generation  299: mean  3.90, best  3.90
   the last 10 observations:  40 inputs,  724 parameters
      generation    0: mean -5.39, best  0.80
      generation  100: mean  3.89, best  3.90
      generation  200: mean  3.85, best  3.90
      generation  299: mean  3.77, best  3.90
   the last 11 observations:  44 inputs,  788 parameters
      generation    0: mean -5.03, best  3.80
      generation  100: mean  7.26, best  8.00
      generation  200: mean  7.93, best  8.00
      generation  299: mean  7.89, best  8.00
   in 1.6 s

2. The learned policies, with the goal north and with it south
   the last  1 observations:   goal north: missed  in 11 steps, return -0.10;   goal south: reached in 11 steps, return  4.00
   the last 10 observations:   goal north: missed  in 11 steps, return -0.10;   goal south: reached in 11 steps, return  4.00
   the last 11 observations:   goal north: reached in 11 steps, return  4.00;   goal south: reached in 11 steps, return  4.00
   every step is in t_maze.csv
@endcode

All three policies learn within 100 generations to walk straight east to the junction: the
corridor looks the same everywhere, and east is right everywhere in it. At the junction they
differ.

With the observation now, and with the last 10, the policy cannot tell the two episodes apart at
the junction: it sees the same thing in both, so it goes the same way in both. It is right in one,
4, and wrong in the other, -0.1, a fitness of 3.9, and no policy with such a window can do better. The window of 10
holds everything but the sign, and does no better than the window of 1: what matters is not how
much the agent remembers but whether it remembers the one observation that counts.

With the last 11 the policy reaches the goal both ways, a fitness of 8. Its window is the shortest
that does: one shorter and the sign has gone. Had the agent taken one step back on the way, it
would have needed a longer window still.

## A fixed window, and what comes next

A window has to be as long as the longest gap between the observation that matters and the action
that needs it, and the agent has to be told how long that is. Here it is the length of the
corridor; make the corridor 100 steps and the window needs 101 observations, 404 inputs, almost all
of them useless. The ways out are a memory that keeps what matters and forgets the rest: a belief,
from a model of the environment, as in \ref bitrl_example_tiger, or a recurrent network that
learns what to keep.

## Things to try

1. Try longer windows, 12 or 20. Do they learn as fast as 11?
2. Make the corridor longer, `LENGTH` in the code. How long a corridor can the evolution
   strategy learn with a window of `LENGTH + 1`?
3. Give the policy a memory of one bit instead: an extra input that is 1 if the sign said north
   and stays so. How small a network solves the maze then?

## The code

\include t_maze.cpp
