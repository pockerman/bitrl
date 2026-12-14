\page bitrl_example_recurrent_ppo A memory that is learned: recurrent PPO on CartPole

In \ref bitrl_example_masked_cart_pole a policy that saw only the position of the cart and the
angle of the pole could not balance it: it could not tell where they were going. A window of
observations, the positions of the step before as well, gave it back what it needed, but the
length of the window had to be chosen, and with noisy sensors the right length was longer. This
example lets the network keep its own memory. Proximal policy optimization (PPO) trains networks
with a gated recurrent unit (GRU) on the positions alone, and compares them with feed-forward
networks that see the positions, or a window of them.

![Above, a feed-forward network that sees only x and theta pushes towards the lean, too late, and the pole falls after 0.8 s. Below, a GRU that sees the same, and remembers what it saw, keeps the pole up for the 10 s](recurrent_ppo.gif)

## What you need

bitrl built with libtorch. The network is
\ref bitrl::rl::algos::pg::RecurrentActorCriticImpl "RecurrentActorCritic" and the solver
\ref bitrl::rl::algos::pg::RecurrentPPO "RecurrentPPO", in `bitrl/rl/algorithms/pg`; the
cart-pole and its wrappers are those of \ref bitrl_example_masked_cart_pole.

## A network with a memory

A recurrent network carries a vector, its hidden state, from step to step. At every step it
reads the observation and the hidden state and writes a new hidden state; the policy and the
value are read from it. What the vector holds is whatever the training finds useful: here,
where the pole was a step ago, or how fast it is going.

`RecurrentActorCritic` puts the observation through a layer of 64 tanh units, then through a
memory cell of 64 units, a GRU or an LSTM, and reads the logits of the actions and the value from
the cell's output. With `MemoryCell::NONE` a second tanh layer takes the place of the cell: the
same network without a memory, for the comparison.

## Training a memory

PPO trains a policy from the steps it has just played. A recurrent policy needs three things more:

- **The steps as sequences.** `RecurrentPPO` plays 8 cart-poles for 128 steps each, carries the
  memory from step to step, and empties it where an episode starts.
- **Where the memory was.** It keeps the memory at the start of every stretch of 16 steps. To
  train, it runs the network again over each stretch from that memory, so that the gradient flows
  back through the memory, for up to 16 steps: truncated backpropagation through time.
- **Minibatches of stretches, not of steps.** Shuffling single steps would break the sequences;
  PPO's passes over the data shuffle whole stretches instead.

@code{.cpp}
using namespace bitrl::rl::algos::pg;

torch::manual_seed(7);
RecurrentActorCritic model(2, 2, 64, MemoryCell::GRU);   // x and theta in, 2 actions out
torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(1.0e-3));

RecurrentPPOConfig config;                 // 128 steps, stretches of 16, 4 passes of 4 minibatches
std::vector<Env> envs;                     // 8 cart-poles that show only x and theta
...
RecurrentPPO<Env> ppo(config, model, optimizer);
for (uint_t i = 0; i < 300; ++i)
{
    const auto stats = ppo.iterate(envs);  // play, then train
}
@endcode

One setting matters more than it looks: `normalize_values`, on by default. CartPole pays 1 for
every step the pole stays up, so with \f$\gamma = 0.99\f$ the returns reach about 100, and the
error of the value reaches thousands. In a network whose policy and value share their layers,
that error swamps the gradient of the policy, the more so once the gradient is clipped to a norm
of 0.5. Without it, PPO here kept even the pole that the full state was shown up for only 193
steps on average after 150 iterations; with it, the value head learns the returns normalized by
their running mean and standard deviation, and all 100 test poles stay up.

## Running the example

@code{.sh}
./recurrent_ppo [--iterations 300] [--seed 7]
python examples/tools/cart_pole_gif.py ff_positions.csv gru_positions.csv \
    --title "Feed-forward, sees x and theta: falls" \
    --title "GRU, sees x and theta, remembers: balances" \
    --out recurrent_ppo.gif
@endcode

It takes about two minutes: five networks, 300 iterations each.

## Output

@code
1. Learning to balance: 300 iterations of 128 steps in each of 8 cart-poles
   feed-forward, the positions
      iteration   50:  11 episodes, mean  77.9 steps
      iteration  100:  13 episodes, mean  73.2 steps
      iteration  150:  16 episodes, mean  66.2 steps
      iteration  200:  11 episodes, mean  81.2 steps
      iteration  250:  16 episodes, mean  68.4 steps
      iteration  300:  15 episodes, mean  75.7 steps
   feed-forward, the positions and the ones before
      iteration   50:   5 episodes, mean 344.6 steps
      iteration  100: no episode ended, every pole stayed up
      iteration  150:   5 episodes, mean 500.0 steps
      iteration  200:   3 episodes, mean 500.0 steps
      iteration  250: no episode ended, every pole stayed up
      iteration  300:   1 episodes, mean 500.0 steps
   GRU, the positions
      iteration   50:   1 episodes, mean 500.0 steps
      iteration  100:   3 episodes, mean 498.3 steps
      iteration  150:   2 episodes, mean 500.0 steps
      iteration  200:   2 episodes, mean 500.0 steps
      iteration  250:   2 episodes, mean 500.0 steps
      iteration  300:   4 episodes, mean 500.0 steps
   feed-forward, the last 4 noisy positions
      iteration   50:   2 episodes, mean 399.5 steps
      iteration  100:   3 episodes, mean 433.7 steps
      iteration  150:   5 episodes, mean 255.4 steps
      iteration  200:   3 episodes, mean 500.0 steps
      iteration  250:   2 episodes, mean 500.0 steps
      iteration  300:   3 episodes, mean 354.0 steps
   GRU, the noisy positions
      iteration   50:   5 episodes, mean 251.2 steps
      iteration  100:   6 episodes, mean 273.2 steps
      iteration  150: no episode ended, every pole stayed up
      iteration  200:   5 episodes, mean 225.6 steps
      iteration  250:   2 episodes, mean 395.5 steps
      iteration  300:   2 episodes, mean 354.5 steps
   in 96.6 s

2. The learned policies, from 100 starts they never trained on
   agent                                            mean steps   balanced for 10 s
   feed-forward, the positions                            74.8          0 of 100
   feed-forward, the positions and the ones before       500.0        100 of 100
   GRU, the positions                                    500.0        100 of 100
   feed-forward, the last 4 noisy positions              491.5         94 of 100
   GRU, the noisy positions                              483.0         88 of 100
   the first start of each is in ff_positions.csv, ff_positions_and_previous.csv,
   gru_positions.csv, ff_noisy_last_4.csv and gru_noisy_positions.csv
@endcode

## A memory instead of a window

With the positions alone, the feed-forward network keeps none of the 100 test poles up, as with
evolution strategies in \ref bitrl_example_masked_cart_pole. It gets about 75 steps, and more
training does not help. Given the positions of the step before as well, it balances all 100.

The GRU, given only the positions, balances all 100 too: nobody told it to remember the angle of
a step ago, or to take a difference, and it learned to. In this run it was also the quickest to
learn: by iteration 50 its poles stayed up for all 500 steps, while the network with the window
was at 345 steps.

With noise, 10 cm on \f$x\f$ and 2 degrees on \f$\theta\f$, the difference of two observations
is mostly noise, and in \ref bitrl_example_masked_cart_pole it took four of them to balance
reliably. The GRU sees one noisy measurement at a time and must average them itself. It does
about as well as the window of four: 88 of 100 against 94 here. Over three seeds, 7, 1 and 2,
the GRU kept 88, 78 and 93 poles up and the window 94, 89 and 82: neither is reliably better.
The window works because someone chose its length; the GRU chose for itself.

The other results hold over the three seeds as well: the positions alone 0 of 100 each time,
the window of two 100 of 100, and the GRU on the positions 100, 98 and 100.

## Things to try

1. Make the stretches shorter, `seq_len = 4`, or longer, 64. How far back does the GRU need its
   gradient to go to learn to balance?
2. Use an LSTM, `MemoryCell::LSTM`. Does it learn faster or slower than the GRU?
3. Turn `normalize_values` off and see what happens to every agent, the full-state one too.

## The code

\include recurrent_ppo.cpp
