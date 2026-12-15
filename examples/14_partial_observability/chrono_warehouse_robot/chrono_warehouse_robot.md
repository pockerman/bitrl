\page bitrl_example_chrono_warehouse_robot The warehouse robot in Project Chrono

The task of \ref bitrl_example_warehouse_robot, now with physics. The robot is bitsim's
differential-drive robot in Project Chrono: motors that take time to reach a speed, wheels that
slip, a body that rubs along a shelf it touches. An action is held for a tenth of a second, so the
robot needs hundreds of them to cross the warehouse, and an episode may last 2000. It has a lidar
of 12 beams and the encoders of its wheels, and does not know where it starts.

PPO trains the same three agents as there, one told its pose, one with a GRU on the beams and the
odometry, and one on the beams and the odometry of the moment; then the agent told its pose acts on
the estimate of a particle filter instead.

**The agents do not learn this task well yet.** The best reaches the goal from 76 starts in 100,
against 99 or 100 in the kinematic warehouse, and most of the others end in a crash. The example is
kept as it is, with its results, as the starting point for that work.

![Top, the agent told its pose drives to the goal. Bottom, the same agent on the estimate of a particle filter: the filter (grey) is sure the robot is by the goal, while it is in the bottom right corner, and the robot drives into the wall.](chrono_warehouse_robot.gif)

## What you need

bitsim built with Project Chrono, and libtorch. Build Chrono in Release: a build without
optimisation is about 110 times slower, and one training takes hours instead of half an hour.
CMake skips the example when bitsim has no Chrono.

## The task

- The warehouse, the goal and the reward are those of
  \ref bitrl::envs::pomdp::WarehouseRobot "WarehouseRobot": every step costs 0.002, each step pays
  the metres by which it brought the robot closer to the goal along the free floor, and reaching
  the goal pays 1.
- The robot drives forward at 0.4 m/s, or turns on the spot at 1.5 rad/s to the left or to the
  right. An action is held for 0.1 s, 20 steps of the physics.
- The observation is the 12 ranges of the lidar, every 30 degrees from straight behind, with noise
  of 5 cm, and the odometry of the last step from the encoders: the distance driven and the angle
  turned.
- Touching a shelf or a wall is a crash: it costs 1 and ends the episode. A robot pressed against a
  shelf by its motors stays there, and an episode that let it would teach nothing for most of its
  2000 steps.
- Every reset builds the world again, so nothing of the last episode remains.

## Changes from the robot's defaults

| Change | Why |
| ------ | --- |
| a shorter chassis, with the wheels near its middle | the robot turns about its wheels; with them at the back, its nose swept into shelves at every turn |
| the lidar above the wheels | on the chassis, the side beams hit the robot's own wheels |
| a collision envelope of 2 mm on the shelves and walls | Bullet's default envelope makes the lidar see corners the map does not have |
| one step standing still at every reset | the lidar sees nothing before Chrono's first step |

A controller that steers down the warehouse's distance field reaches the goal from 20 starts in 20,
with no crash, so the robot can do the task.

## Results

From 100 starts the agents never trained on, the number that reach the goal and, in brackets, the
number that crash:

| agent | seed 7 | seed 1 | seed 2 | seed 7, 2000 iterations |
| ----- | ------ | ------ | ------ | ----------------------- |
| told its pose | 46 (35) | 51 (49) | 58 (42) | 69 (31) |
| the beams and the odometry | 0 (1) | 0 (11) | 0 (16) | 0 (23) |
| GRU, the beams and the odometry | 0 (74) | 0 (3) | 0 (10) | 76 (21) |
| told its pose, then a filter of 1000 | 41 (28) | 44 (50) | 45 (49) | 45 (53) |
| told its pose, then a filter of 3000 | 39 (25) | 44 (56) | 43 (55) | 53 (47) |

- Crashes are most of the failures; the rest run out the 2000 steps.
- Training longer helps the most: with 2000 iterations instead of 1000 the GRU goes from none to 76,
  and the agent told its pose from 46 to 69.
- The filter costs the agent told its pose between 1 and 16 starts. When the filter is sure of the
  wrong place, as in the GIF, the policy acts as if it were there.

## Running the example

@code{.sh}
./chrono_warehouse_robot [--iterations 1000] [--seed 7] [--tests 100]
python examples/tools/warehouse_robot_gif.py told.csv filter_3000.csv \
    --title "Told its pose: reaches the goal in 164 steps" \
    --title "Told its pose in training, then a filter of 3000: crashes into the wall" \
    --every 2 --map warehouse_map.csv --out chrono_warehouse_robot.gif
@endcode

With Chrono in Release, a step of the robot takes about 1.1 ms, an iteration of training 1.2 to
1.9 s, and a run of 1000 iterations about an hour and a half for the three agents and the tests.
The GIF above is from the run of 2000 iterations, seed 7.

## Output

The test of the run of 2000 iterations, seed 7:

@code
2. From 100 starts they never trained on
   agent                                               reached the goal   mean steps     crashed
   feed-forward, told its pose                                69 of 100        156.1         31
   feed-forward, the beams and the odometry                    0 of 100          0.0         23
   GRU, the beams and the odometry                            76 of 100        249.5         21
   told its pose in training, then a filter of 1000           45 of 100        123.5         53
   told its pose in training, then a filter of 3000           53 of 100        136.7         47
   the first start of each is in told.csv, beams.csv, gru.csv and filter_<n>.csv,
   the warehouse in warehouse_map.csv
@endcode
