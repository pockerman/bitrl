#ifndef BITRL_ENVS_POMDP_WAREHOUSE_ROBOT_H
#define BITRL_ENVS_POMDP_WAREHOUSE_ROBOT_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/env_base.h"
#include "bitrl/envs/env_types.h"
#include "bitrl/envs/time_step.h"
#include "bitsim/planning/box_world.h"

#include <any>
#include <array>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief A robot that must find its way to the goal of a warehouse without knowing where it
/// starts.
///
/// The warehouse is bitsim::planning::BoxWorld::warehouse(), 8 by 5 m, with shelves and a wall
/// with a door. An episode starts with the robot, a disc of 0.25 m, anywhere on the free floor
/// at any heading, drawn with the seed of the reset. It must reach the goal, at (7.5, 4.5),
/// within `goal_radius`. It has three actions, each taking half a second:
/// - 0, drive forward `step_length`;
/// - 1 and 2, turn on the spot by `turn` to the left and to the right.
///
/// The robot moves with noise: a drive goes about 5% further or shorter and turns by a degree or
/// so, a turn turns about 5% more or less. A drive that would hit a shelf or a wall does not
/// happen: the robot stays where it is.
///
/// The robot does not know where it is. Its observation is what a real one would have,
/// `N_BEAMS + 2` numbers:
/// - the ranges of 12 beams, every 30 degrees from its heading, with noise of `range_noise`,
///   divided by their reach, `max_range`, so in [0, 1];
/// - its odometry over the last step: the distance it drove, divided by `step_length`, and the
///   angle it turned, divided by `turn`, both with noise. A drive into a wall reads 0.
///
/// hidden_state() is the pose, [x, y, yaw], which the agent should not act on. A critic may
/// learn from it, and a planner may check against it.
///
/// Every step costs 0.01, and a drive into a wall 0.1 more. Reaching the goal pays 1 and ends
/// the episode. The reward is shaped by the shortest distance to the goal on the free floor:
/// every step pays the metres by which it brought the robot closer, and charges those by which
/// it took it away. Shaping by a potential leaves the best policy as it was, and tells a policy
/// that has not found the goal yet which way it lies. After `max_steps` steps the episode ends,
/// and its time step's "truncated" is true.
///
/// Make options, all optional: "max_steps" (uint_t, 300), "step_length" (real_t, 0.15 m),
/// "turn" (real_t, pi / 6), "goal_radius" (real_t, 0.4 m), "max_range" (real_t, 3 m),
/// "range_noise" (real_t, 0.05 m). Reset option: "seed" (uint_t).
///
class WarehouseRobot final
    : public EnvBase<TimeStep<std::vector<real_t>>,
                     ContinuousVectorStateDiscreteActionEnv<14, 3, 0, real_t>>
{
  public:
    typedef EnvBase<TimeStep<std::vector<real_t>>,
                    ContinuousVectorStateDiscreteActionEnv<14, 3, 0, real_t>>
        base_type;
    typedef typename base_type::time_step_type time_step_type;
    typedef typename base_type::state_type state_type;
    typedef typename base_type::action_type action_type;
    typedef state_type observation_type;
    /// [x, y, yaw]: the centre of the robot [m] and its heading [rad]
    typedef std::vector<real_t> hidden_state_type;

    static constexpr uint_t N_BEAMS = 12;
    static constexpr action_type FORWARD = 0;
    static constexpr action_type LEFT = 1;
    static constexpr action_type RIGHT = 2;

    WarehouseRobot();

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override;

    void close() override;

    ///
    /// \brief Start an episode with the next seed
    ///
    time_step_type reset() override;

    ///
    /// \brief Start an episode with the given seed
    ///
    time_step_type reset(uint_t seed);

    time_step_type step(const action_type &action) override;

    ///
    /// \brief The pose, [x, y, yaw]
    ///
    hidden_state_type hidden_state() const { return {x_, y_, yaw_}; }

    ///
    /// \brief The ranges of the beams from a pose, without noise, as the map predicts them: what
    /// a filter that knows the map compares the observation with
    ///
    std::array<real_t, N_BEAMS> predicted_ranges(real_t x, real_t y, real_t yaw) const;

    ///
    /// \brief The shortest distance from (x, y) to the goal on the free floor [m], on a grid of
    /// 0.1 m, along the ways that leave the robot 5 cm to spare: a gap it fits only exactly does
    /// not count as a way
    ///
    real_t distance_to_goal(real_t x, real_t y) const;

    const bitsim::planning::BoxWorld &world() const noexcept { return world_; }

    uint_t n_steps() const noexcept { return n_steps_; }
    uint_t max_steps() const noexcept { return max_steps_; }
    real_t step_length() const noexcept { return step_length_; }
    real_t turn() const noexcept { return turn_; }
    real_t goal_radius() const noexcept { return goal_radius_; }
    real_t max_range() const noexcept { return max_range_; }
    real_t range_noise() const noexcept { return range_noise_; }

    ///
    /// \brief The noise of the motion: the standard deviations of the distance (relative), of
    /// the heading of a drive [rad] and of a turn (relative)
    ///
    static constexpr real_t DRIVE_NOISE = 0.05;
    static constexpr real_t DRIVE_YAW_NOISE = 0.02;
    static constexpr real_t TURN_NOISE = 0.05;
    ///
    /// \brief The noise of the odometry, relative to what it measures
    ///
    static constexpr real_t ODOMETRY_NOISE = 0.05;

  private:
    bitsim::planning::BoxWorld world_;
    uint_t max_steps_{300};
    real_t step_length_{0.15};
    real_t turn_{0.0};
    real_t goal_radius_{0.4};
    real_t max_range_{3.0};
    real_t range_noise_{0.05};

    real_t x_{0.0};
    real_t y_{0.0};
    real_t yaw_{0.0};
    uint_t n_steps_{0};
    std::mt19937 rng_;

    // the shortest distance to the goal of every cell of a grid of 0.1 m
    std::vector<real_t> distance_field_;
    uint_t n_cols_{0};
    uint_t n_rows_{0};

    void compute_distance_field_();
    real_t nearest_(real_t x, real_t y, int c, int r, int reach) const;
    state_type observe_(real_t measured_distance, real_t measured_turn);
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_WAREHOUSE_ROBOT_H
