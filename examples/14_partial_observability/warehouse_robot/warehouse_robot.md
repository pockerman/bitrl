\page bitrl_example_warehouse_robot Acting without knowing where you are: a robot in a warehouse

The robots of \ref bitrl_example_recurrent_ppo and \ref bitrl_example_asymmetric_ppo balanced a
pole without seeing its velocities. This one must find its way. A robot is switched on somewhere
in a warehouse it has a map of, and must drive to the goal, through a door and round the shelves.
It has 12 range beams and its odometry, and no idea of its pose. In bitsim's
\ref bitsim_example_monte_carlo_localization a particle filter found such a robot from its scans.
Here the question is how to *act*: with a memory that a network learns, or with a filter that
works out where the robot is and a policy that acts as if that were so.

![Above, a GRU that sees the beams and the odometry drives round the shelf to the goal, gold, in 59 steps. Below, a policy trained knowing its pose, given a particle filter's estimate instead: the particles, grey, have gathered near the goal, while the robot is really in the corner below, which looks the same to its beams. Sure that it has nearly arrived, it stays there](warehouse_robot.gif)

## What you need

bitrl built with libtorch, and bitsim 12.1 or later, for its particle filter. The environment is
\ref bitrl::envs::pomdp::WarehouseRobot "WarehouseRobot", in `bitrl/envs/pomdp`, and the solver
\ref bitrl::rl::algos::pg::RecurrentPPO "RecurrentPPO", as in \ref bitrl_example_recurrent_ppo.

## The task

`WarehouseRobot` is a robot in bitsim's `BoxWorld::warehouse()`, 8 by 5 m, with three shelves and
a wall with a door. An episode starts with the robot anywhere on the free floor, at any heading.
It must come within 0.4 m of the goal, in the far corner, within 300 steps. Each step it drives
15 cm forward or turns 30 degrees on the spot, with a few percent of noise, and a drive into a
shelf does not happen.

The observation is what a real robot would have: the 12 ranges, every 30 degrees, with 5 cm of
noise, and the odometry of the last step, the distance and the angle, with noise. Its pose is
`hidden_state()`: the agent does not see it.

Every step costs 0.01 and a drive into a shelf 0.1 more; the goal pays 1. Until the agent has
found the goal, that is no help, so the reward is shaped: every step pays the metres by which it
brought the robot closer to the goal, along the shortest way on the free floor. This is shaping by
a potential, which leaves the best policy as it was. The shortest ways are on a grid of 10 cm and
keep 5 cm clear of the shelves. A first version let them through a 0.5 m gap between a shelf and
the wall, exactly the robot's width, and the shaping led every agent into a pocket it could not
leave.

## The agents

PPO trains three networks of 64 units, for 1000 iterations of 128 steps in 8 robots:

- **Told its pose.** It sees \f$(x, y, \cos\psi, \sin\psi)\f$ and the beams. It shows how well
  the task can be done.
- **The beams and the odometry**, with a feed-forward network: what the robot senses at the
  moment, and nothing before.
- **A GRU on the beams and the odometry**, with a memory that can piece together where the robot
  is from what it has sensed and how it has moved.

Then a fourth way to act, with no more training. The network that was told its pose is given
what a particle filter works out instead: the wrapper `Believed` keeps bitsim's `ParticleFilter`
of poses, moved by the odometry and weighed by the beams against the map, and passes on the centre
and heading of its strongest cluster in place of the pose. This is *certainty equivalence*: train
where the pose is known, in simulation, and act on the best estimate where it is not.

## What happens

@code
   agent                                               reached the goal   mean steps
   feed-forward, told its pose                                98 of 100         48.5
   feed-forward, the beams and the odometry                   92 of 100        140.2
   GRU, the beams and the odometry                           100 of 100         80.8
   told its pose in training, then a filter of 300            59 of 100         61.4
   told its pose in training, then a filter of 1000           76 of 100         52.9
   told its pose in training, then a filter of 3000           86 of 100         53.4
@endcode

Over three seeds, 7, 1 and 2, out of 100 starts none of them trained on:

| agent | reached the goal | mean steps |
|---|---|---|
| told its pose | 98, 98, 97 | 48 to 53 |
| the beams and the odometry | 92, 95, 99 | 97 to 140 |
| GRU | 100, 99, 99 | 81 to 93 |
| told its pose, then a filter of 300 | 59, 58, 61 | 55 to 65 |
| told its pose, then a filter of 1000 | 76, 74, 75 | 53 to 55 |
| told its pose, then a filter of 3000 | 86, 82, 82 | 53 to 57 |

The GRU gets there nearly always, but takes 30 to 40 steps longer than the agent that knows where
it is: it has to find out first, and it does so as it goes.

The feed-forward network on the beams gets there almost as often, and slowest of all. It cannot
know where it is, so it has learned something that works without knowing, most likely to follow
the walls round until the goal comes into view.

The policy on the filter's estimate is the quickest when it arrives, almost as quick as the one
that knows its pose, because when the filter is right it *is* that agent. It fails more often,
and more often the fewer particles the filter has. On random drives in this warehouse, a filter
of 300 particles has its estimate within 30 cm of the robot only 17 to 46 percent of the time,
and one of 3000, 70 to 85 percent. The policy trusts the estimate completely. When the filter is
sure of the wrong place, as in the GIF, where the corner by the goal looks like the corner below
it, the policy acts as if it were there, and nothing it does tells the filter otherwise.

## Why not train on the belief?

A network can also be trained on what the filter gives, so that it learns how far to trust it.
That costs a filter in every step of training: with 300 particles it took six minutes instead of
one and a half, and the network reached the goal in 67, 63 and 42 of 100 starts, worse than the
policy trained on the pose. A filter of 3000 particles in every step would have taken an hour.
Certainty equivalence needs a filter only where the policy is used.

## Running the example

@code{.sh}
./warehouse_robot [--iterations 1000] [--seed 7] [--tests 100]
python examples/tools/warehouse_robot_gif.py gru.csv filter_3000.csv \
    --title "GRU, beams and odometry" \
    --title "Told its pose in training, then a filter of 3000" \
    --every 3 --out warehouse_robot.gif
@endcode

It takes about six minutes: three networks of 1000 iterations, then 600 test episodes, the last
300 with particle filters.

## Output

@code
1. Training: 1000 iterations of 128 steps in each of 8 robots
   feed-forward, told its pose
      iteration   50:  11 episodes, mean  143.8 steps, return   3.11
      iteration  100:  12 episodes, mean  139.4 steps, return   4.62
      iteration  150:  14 episodes, mean   84.9 steps, return   3.80
      iteration  200:  17 episodes, mean   60.3 steps, return   6.05
      iteration  250:  13 episodes, mean   74.9 steps, return   5.27
      iteration  300:  14 episodes, mean   65.0 steps, return   6.26
      iteration  350:  19 episodes, mean   73.2 steps, return   5.31
      iteration  400:  14 episodes, mean   68.2 steps, return   6.23
      iteration  450:  16 episodes, mean   67.0 steps, return   5.72
      iteration  500:  23 episodes, mean   51.5 steps, return   5.53
      iteration  550:  18 episodes, mean   56.2 steps, return   6.01
      iteration  600:  24 episodes, mean   43.3 steps, return   4.42
      iteration  650:  16 episodes, mean   53.3 steps, return   5.84
      iteration  700:  18 episodes, mean   73.2 steps, return   3.77
      iteration  750:  18 episodes, mean   46.8 steps, return   5.47
      iteration  800:  17 episodes, mean   69.3 steps, return   2.42
      iteration  850:  15 episodes, mean   64.9 steps, return   6.87
      iteration  900:  18 episodes, mean   61.0 steps, return   6.88
      iteration  950:  18 episodes, mean   54.7 steps, return   6.37
      iteration 1000:  21 episodes, mean   55.8 steps, return   6.26
      in 78.2 s
   feed-forward, the beams and the odometry
      iteration   50:   7 episodes, mean  300.0 steps, return  -2.44
      iteration  100:   1 episodes, mean  300.0 steps, return  -2.35
      iteration  150:   8 episodes, mean  300.0 steps, return  -1.09
      iteration  200:   7 episodes, mean  300.0 steps, return  -3.25
      iteration  250:   1 episodes, mean  300.0 steps, return   3.61
      iteration  300:   8 episodes, mean  300.0 steps, return  -3.39
      iteration  350:   7 episodes, mean  300.0 steps, return  -1.09
      iteration  400:   1 episodes, mean  300.0 steps, return  -3.55
      iteration  450:   8 episodes, mean  300.0 steps, return   0.06
      iteration  500:   7 episodes, mean  300.0 steps, return  -1.39
      iteration  550:   1 episodes, mean  300.0 steps, return   1.39
      iteration  600:   8 episodes, mean  300.0 steps, return  -1.51
      iteration  650:   7 episodes, mean  300.0 steps, return   0.01
      iteration  700:   1 episodes, mean  300.0 steps, return   0.87
      iteration  750:   8 episodes, mean  300.0 steps, return  -1.52
      iteration  800:   7 episodes, mean  300.0 steps, return   0.48
      iteration  850:   4 episodes, mean  233.8 steps, return   0.77
      iteration  900:   4 episodes, mean  211.0 steps, return   2.29
      iteration  950:   6 episodes, mean  228.7 steps, return   3.43
      iteration 1000:   5 episodes, mean  239.4 steps, return   6.42
      in 79.5 s
   GRU, the beams and the odometry
      iteration   50:   8 episodes, mean  300.0 steps, return  -2.50
      iteration  100:   1 episodes, mean  300.0 steps, return  -2.02
      iteration  150:   6 episodes, mean  300.0 steps, return  -1.79
      iteration  200:   7 episodes, mean  300.0 steps, return  -0.97
      iteration  250:   1 episodes, mean  300.0 steps, return   3.13
      iteration  300:   6 episodes, mean  300.0 steps, return  -2.68
      iteration  350:   5 episodes, mean  257.4 steps, return  -0.10
      iteration  400:   3 episodes, mean  134.0 steps, return   3.63
      iteration  450:   5 episodes, mean  189.4 steps, return   5.02
      iteration  500:   6 episodes, mean  124.8 steps, return   3.84
      iteration  550:   7 episodes, mean  122.9 steps, return   6.47
      iteration  600:   9 episodes, mean  130.0 steps, return   5.78
      iteration  650:   9 episodes, mean  137.6 steps, return   4.00
      iteration  700:   9 episodes, mean  101.3 steps, return   5.56
      iteration  750:   9 episodes, mean   97.9 steps, return   5.85
      iteration  800:  14 episodes, mean   93.3 steps, return   5.12
      iteration  850:  11 episodes, mean   82.5 steps, return   5.52
      iteration  900:  11 episodes, mean  114.1 steps, return   5.89
      iteration  950:  10 episodes, mean   91.3 steps, return   6.06
      iteration 1000:   7 episodes, mean   80.1 steps, return   6.15
      in 143.8 s
   in 301.5 s

2. From 100 starts they never trained on
   agent                                               reached the goal   mean steps
   feed-forward, told its pose                                98 of 100         48.5
   feed-forward, the beams and the odometry                   92 of 100        140.2
   GRU, the beams and the odometry                           100 of 100         80.8
   told its pose in training, then a filter of 300            59 of 100         61.4
   told its pose in training, then a filter of 1000           76 of 100         52.9
   told its pose in training, then a filter of 3000           86 of 100         53.4
   the first start of each is in told.csv, beams.csv, gru.csv and filter_<n>.csv,
   the warehouse in warehouse_map.csv
@endcode

## Things to try

1. Give the GRU the critic of \ref bitrl_example_asymmetric_ppo, one that reads the pose. Does it
   learn faster?
2. Give the policy on the filter's estimate the share of the weight in the cluster too, how sure
   the filter is, and train it on the pose with that share set to 1. Can it learn to look around
   when the share is small?
3. Kidnap the robot halfway: which agents notice?

## The code

\include warehouse_robot.cpp
