\page bitrl_example_asymmetric_ppo A critic that sees what the policy cannot: asymmetric actor-critic

In \ref bitrl_example_recurrent_ppo a GRU learned to balance the cart-pole from the position of
the cart and the angle of the pole alone. Its critic, the value head that judges how good things
are, read the same memory, and had to work out the velocities before it could judge. In a
simulator there is no need: the full state is there all along. An asymmetric actor-critic lets
the critic read it, while the policy still sees only what a real cart-pole's sensors would give.
The critic is needed only for training, so the trained policy needs nothing more. This example
trains the networks of \ref bitrl_example_recurrent_ppo both ways and compares them.

![Above, a feed-forward network whose critic sees the full state still sees only x and theta itself, and the pole falls after 1.3 s. Below, a GRU that sees noisy x and theta, trained with a critic that sees the state, keeps the pole up for the 10 s](asymmetric_ppo.gif)

## What you need

bitrl built with libtorch. The network is
\ref bitrl::rl::algos::pg::RecurrentActorCriticImpl "RecurrentActorCritic" and the solver
\ref bitrl::rl::algos::pg::RecurrentPPO "RecurrentPPO", in `bitrl/rl/algorithms/pg`, as in
\ref bitrl_example_recurrent_ppo; the cart-pole and its wrappers are those of
\ref bitrl_example_masked_cart_pole.

## An asymmetric network

Give `RecurrentActorCritic` a fifth argument, the number of critic inputs, and the critic no
longer reads the memory. It reads a state of its own through two layers of tanh units, its own
too, and only the value head comes after them. The policy is the same as before: the
observation, a layer of tanh units, the GRU, the logits.

`RecurrentPPO` fills the critic inputs from `env.hidden_state()` at every step. The observation
wrappers of `bitrl/envs/pomdp` give the state of the environment they wrap there, so a cart-pole
that shows only \f$x\f$ and \f$\theta\f$, or noisy ones, gives the critic all four numbers,
\f$[x, \dot{x}, \theta, \dot{\theta}]\f$:

@code{.cpp}
using namespace bitrl::rl::algos::pg;

// x and theta in, 2 actions out; the critic reads the 4 numbers of the state
RecurrentActorCritic model(2, 2, 64, MemoryCell::GRU, 4);
torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(1.0e-3));
RecurrentPPO<Env> ppo(RecurrentPPOConfig{}, model, optimizer);   // Env has hidden_state()
...
// acting needs only the observation; the critic inputs change only the value
auto [logits, value, next] = model->step(obs, start, memory, torch::zeros({1, 4}));
@endcode

Two things change. The critic learns the value of the state, which it is shown, instead of the
value of a history, from which it must first work out the state, so the advantages that train
the policy should be less noisy. And the error of the value no longer trains the memory, which now
learns only what the policy needs.

## What happens

@code
   agent                                            learned at  mean steps  balanced for 10 s
   feed-forward, the positions; critic on the state      never        71.4          0 of 100
   GRU, the positions                                       31       500.0        100 of 100
   GRU, the positions; critic on the state                  67       500.0        100 of 100
   GRU, the noisy positions                                 51       483.0         88 of 100
   GRU, the noisy positions; critic on the state            39       495.4         97 of 100
@endcode

*Learned at* is the first iteration whose episodes lasted 450 steps on average.

A critic that sees everything cannot make up for a policy that remembers nothing. The
feed-forward network still sees only the positions, and it balances no better than it did in
\ref bitrl_example_recurrent_ppo, for about 70 steps. The critic judges the policy; it does not
act.

On the clean positions the GRU balances every test pole either way. The critic on the state
did not make it learn faster: here it got there at iteration 67 instead of 31. Over five seeds,
7, 1, 2, 3 and 4, it was later in three and earlier in two. Working out the velocities from two
clean positions is easy, and the critic gains little by being told them.

On the noisy positions it helps every time. The difference of two noisy measurements is mostly
noise, and a critic that must work out the state from them judges badly; one that is shown the
state judges well. Over the same five seeds the GRU kept 97, 91, 99, 97 and 99 of the 100 test
poles up with the critic on the state, and 88, 78, 93, 93 and 73 with the critic on its memory.
It also got to 450 steps sooner in four of the five.

The policy was the same network in both cases, seeing the same noisy measurements. What
changed is only how good the signal was that trained it.

## Running the example

@code{.sh}
./asymmetric_ppo [--iterations 300] [--seed 7]
python examples/tools/cart_pole_gif.py ff_positions_state_critic.csv gru_noisy_state_critic.csv \
    --title "Feed-forward, critic sees the state: falls" \
    --title "GRU, noisy x and theta, critic sees the state: balances" \
    --out asymmetric_ppo.gif
@endcode

It takes about two and a half minutes: five networks, 300 iterations each.

## Output

@code
1. Learning to balance: 300 iterations of 128 steps in each of 8 cart-poles
   feed-forward, the positions; critic on the state
      iteration   50:  13 episodes, mean  62.6 steps
      iteration  100:  12 episodes, mean  76.2 steps
      iteration  150:  11 episodes, mean  78.4 steps
      iteration  200:  12 episodes, mean  79.6 steps
      iteration  250:  16 episodes, mean  67.1 steps
      iteration  300:  14 episodes, mean  80.6 steps
   GRU, the positions
      iteration   50:   1 episodes, mean 500.0 steps
      iteration  100:   3 episodes, mean 498.3 steps
      iteration  150:   2 episodes, mean 500.0 steps
      iteration  200:   2 episodes, mean 500.0 steps
      iteration  250:   2 episodes, mean 500.0 steps
      iteration  300:   4 episodes, mean 500.0 steps
   GRU, the positions; critic on the state
      iteration   50:   3 episodes, mean 282.7 steps
      iteration  100: no episode ended, every pole stayed up
      iteration  150:   4 episodes, mean 500.0 steps
      iteration  200:   4 episodes, mean 500.0 steps
      iteration  250:   2 episodes, mean 500.0 steps
      iteration  300: no episode ended, every pole stayed up
   GRU, the noisy positions
      iteration   50:   5 episodes, mean 251.2 steps
      iteration  100:   6 episodes, mean 273.2 steps
      iteration  150: no episode ended, every pole stayed up
      iteration  200:   5 episodes, mean 225.6 steps
      iteration  250:   2 episodes, mean 395.5 steps
      iteration  300:   2 episodes, mean 354.5 steps
   GRU, the noisy positions; critic on the state
      iteration   50:   6 episodes, mean 216.2 steps
      iteration  100:   2 episodes, mean 439.5 steps
      iteration  150:   5 episodes, mean 461.2 steps
      iteration  200:   3 episodes, mean 500.0 steps
      iteration  250:   1 episodes, mean 500.0 steps
      iteration  300:   2 episodes, mean 500.0 steps
   in 151.0 s

2. The learned policies, from 100 starts they never trained on
   agent                                            learned at  mean steps  balanced for 10 s
   feed-forward, the positions; critic on the state      never        71.4          0 of 100
   GRU, the positions                                       31       500.0        100 of 100
   GRU, the positions; critic on the state                  67       500.0        100 of 100
   GRU, the noisy positions                                 51       483.0         88 of 100
   GRU, the noisy positions; critic on the state            39       495.4         97 of 100
   learned at: the first iteration whose episodes lasted 450 steps on average
   the first start of each is in ff_positions_state_critic.csv, gru_positions.csv,
   gru_positions_state_critic.csv, gru_noisy.csv and gru_noisy_state_critic.csv
@endcode

## Things to try

1. Give the critic only part of the state, the velocities, with a wrapper whose
   `hidden_state()` returns them. Is that enough?
2. Make the noise larger, 20 cm and 4 degrees. Does the gap between the two critics grow?
3. Turn `normalize_values` off. Does the separate critic, whose error no longer reaches the
   policy's layers, still need it?

## The code

\include asymmetric_ppo.cpp
