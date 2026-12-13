\page bitrl_example_masked_cart_pole CartPole without its velocities: partial observability

A policy for CartPole is usually given the whole state of the cart and the pole: where the cart
is, how fast it moves, the angle of the pole and how fast it turns. Real sensors seldom give all
of that. A camera or an encoder measures where things are, not how fast they move, and it measures
with noise. An agent that sees only part of the state acts in a *partially observable* environment.

This example takes the velocities away from CartPole and shows what that does to what a policy can
learn, and how a short memory of past observations gives back what was taken away, even when
those observations are noisy.

![Two policies from the same start: the one that sees only the positions falls after 1.1 s, the one that also sees the positions before balances](masked_cart_pole.gif)

## What you need

Nothing beyond bitrl. The environment is
\ref bitrl::envs::classic_control::CartPole "CartPole", simulated in the example's own process,
and the policies are \ref bitrl::rl::algos::es::MLPPolicy "MLPPolicy" networks, learned by the
\ref bitrl::rl::algos::es::EvolutionStrategy "EvolutionStrategy" of
\ref bitrl_example_es_cart_pole_swing_up, without libtorch.

## Partial observability

In a Markov decision process the agent sees the state \f$s_t\f$, and the state is all it needs: what
happens next depends on \f$s_t\f$ and the action, not on how the agent got there. In a *partially
observable* Markov decision process, a POMDP, the agent sees an observation \f$o_t\f$ that depends on
the state but does not tell all of it. Two different states can give the same observation, and the
best action in one can be the worst in the other.

CartPole's state is \f$[x, \dot x, \theta, \dot\theta]\f$. Hide the velocities and the agent sees
\f$[x, \theta]\f$. A pole leaning 3 degrees to the right can be falling to the right, and need a push to
the right, or swinging back up, and need a push to the left; \f$[x, \theta]\f$ is the same in both
cases. A policy that sees only \f$[x, \theta]\f$ has to push the same way in both, and is wrong in one
of them.

What one observation does not tell, a few of them in a row do: the angle a step ago and the angle
now give \f$\dot\theta \approx (\theta_t - \theta_{t-1}) / \Delta t\f$. A policy that remembers its
past observations acts on more than the last one, and the methods for POMDPs differ in what they
remember: a few observations, a *belief* about the state, or a memory a network learns.

## Making an environment partially observable

The wrappers in `bitrl/envs/pomdp` change what an environment lets the agent see. A wrapper is an
environment itself, so the solvers and the other wrappers take it like any other:

@code{.cpp}
using bitrl::envs::classic_control::CartPole;
using namespace bitrl::envs::pomdp;

// x and theta, components 0 and 2; the velocities are hidden
MaskObservation<CartPole> positions(CartPole(), {0, 2});

// [x', theta', x, theta]: the positions of the step before, then of this one
ObservationHistory<MaskObservation<CartPole>> with_memory(MaskObservation<CartPole>(CartPole(), {0, 2}), 2);

// x measured with a standard deviation of 10 cm and theta with one of 2 degrees, the last 4 times
typedef NoisyObservation<MaskObservation<CartPole>> NoisyPositions;
ObservationHistory<NoisyPositions> noisy(NoisyPositions(MaskObservation<CartPole>(CartPole(), {0, 2}), {0.1, 0.035}), 4);

noisy.make("v1", {{"max_steps", uint_t(500)}}, {});
auto step = noisy.reset(7);   // the same seed, the same start and the same noise
step.observation();           // 8 numbers: what the agent sees
noisy.hidden_state();         // [x, x_dot, theta, theta_dot]: what it does not
@endcode

- \ref bitrl::envs::pomdp::MaskObservation "MaskObservation" keeps the components it is given and
  hides the others.
- \ref bitrl::envs::pomdp::NoisyObservation "NoisyObservation" adds normal noise to every
  component, with a standard deviation for each or one for all. The noise is the same on every
  machine, and `reset(seed)` starts it from the seed, so an episode can be repeated exactly.
- \ref bitrl::envs::pomdp::ObservationHistory "ObservationHistory" gives the last few
  observations, the oldest first. At the start of an episode the first observation fills every
  place.

Every wrapper keeps the state it hides: `hidden_state()` returns the state of the innermost
environment, through any number of wrappers. The agent should not act on it. It is there to check
the agent, to draw what happened, as this example does for its GIF, and for a critic that learns in
simulation what the agent cannot see. An environment with `observation_type`, `hidden_state_type`
and `hidden_state()` meets
\ref bitrl::envs::pomdp::partially_observable_env_concept "partially_observable_env_concept".

## The experiment

The same evolution strategy learns a policy for each of five ways of seeing the cart-pole. Each
policy is a network with one layer of 8 tanh units that picks a push to the left or to the right,
and its inputs are the observation scaled to about [-1, 1]. Its fitness is the number of steps the
pole stays up, at most 500, 10 s. Every generation plays 64 episodes, and training lasts 300
generations. Each policy is then tested from 100 starts it never trained on.

## Running the example

@code{.sh}
./masked_cart_pole [--generations 300]
python examples/tools/cart_pole_gif.py positions.csv positions_and_previous.csv \
    --title "Sees x and theta: falls" \
    --title "Sees x and theta, and the x and theta before: balances" \
    --out masked_cart_pole.gif
@endcode

## Output

@code
1. Learning to balance, 300 generations of 64 episodes, from
   the full state: 4 inputs, 58 parameters
      generation    0: mean  62.7 steps, best 500
      generation  100: mean 500.0 steps, best 500
      generation  200: mean 500.0 steps, best 500
      generation  299: mean 500.0 steps, best 500
   the positions: 2 inputs, 42 parameters
      generation    0: mean   8.7 steps, best  10
      generation  100: mean  69.6 steps, best 122
      generation  200: mean  70.8 steps, best 122
      generation  299: mean  67.1 steps, best 114
   the positions and the ones before: 4 inputs, 58 parameters
      generation    0: mean  21.4 steps, best  73
      generation  100: mean 499.3 steps, best 500
      generation  200: mean 496.9 steps, best 500
      generation  299: mean 497.4 steps, best 500
   noisy positions and the ones before: 4 inputs, 58 parameters
      generation    0: mean  20.3 steps, best  58
      generation  100: mean 268.3 steps, best 500
      generation  200: mean 253.5 steps, best 500
      generation  299: mean 282.2 steps, best 500
   noisy positions and the three before: 8 inputs, 90 parameters
      generation    0: mean  10.0 steps, best  22
      generation  100: mean 420.6 steps, best 500
      generation  200: mean 475.7 steps, best 500
      generation  299: mean 465.1 steps, best 500
   in 61.6 s

2. The learned policies, from 100 starts they never trained on
   what the policy sees                     mean steps   balanced for 10 s
   the full state                                500.0        100 of 100
   the positions                                  68.8          0 of 100
   the positions and the ones before             500.0        100 of 100
   noisy positions and the ones before           350.0         39 of 100
   noisy positions and the three before          486.7         93 of 100
   the first start of each is in full_state.csv, positions.csv,
   positions_and_previous.csv, noisy_last_2.csv and noisy_last_4.csv
@endcode

With the full state the task is easy: within 100 generations every episode lasts all 500 steps.
With the positions alone the policy never gets past about 70 steps on average, and keeps none of
the 100 test poles up for 10 s. More generations do not help, and neither would a bigger network:
the information is not in what the policy sees. It learns to push towards the lean, which comes too
late: in the top half of the GIF the pole swings 3.4 degrees one way, 3.7 the other, then 5.1 and
8.9, and falls after 1.1 s.

Give the policy the positions of the step before as well, and it balances the pole from all 100
starts, as well as the policy that sees the velocities. Nothing tells the network to take a
difference: it finds that the two angles together say where the pole is going.

Noise changes that. With 2 degrees of noise on \f$\theta\f$, the difference of two angles is off by
about \f$2\sqrt 2 \approx 2.8\f$ degrees, while a balanced pole turns about a quarter of a degree in a
step: the estimate of \f$\dot\theta\f$ from two observations is mostly noise. The policy that sees two noisy
observations keeps the pole up from 39 of the 100 starts. Four observations span three steps, so
the change they show is three times larger against the same noise: that policy keeps the pole up
from 93 starts.

## A fixed memory, and what comes next

`ObservationHistory` is the simplest memory, and the agent has to be told how much of it it needs.
Too little, and the noise or the hidden state wins; too much, and the network has more inputs to
learn from. The next examples remember in other ways: a *belief*, a distribution over the states
the agent may be in, updated with Bayes' rule from a model of the environment, and memories that
a recurrent network learns.

## Things to try

1. Hide the angle of the pole too, `MaskObservation<CartPole>(CartPole(), {0})`. Can a history
   of positions of the cart alone balance the pole?
2. Raise the noise until four observations are not enough. How long a history does it take then?
3. Give the noisy observations, without a history, to the policy: `NoisyObservation` on the full
   state. How much noise does it take to make a difference?

## The code

\include masked_cart_pole.cpp
