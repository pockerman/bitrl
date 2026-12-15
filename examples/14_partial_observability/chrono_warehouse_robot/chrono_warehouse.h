#ifndef CHRONO_WAREHOUSE_ROBOT_CHRONO_WAREHOUSE_H
#define CHRONO_WAREHOUSE_ROBOT_CHRONO_WAREHOUSE_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/env_base.h"
#include "bitrl/envs/env_types.h"
#include "bitrl/envs/pomdp/warehouse_robot.h"
#include "bitrl/envs/time_step.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/planning/box_world.h"
#include "bitsim/rigid_bodies/chrono_robots/contact_counter.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <any>
#include <array>
#include <cmath>
#include <fstream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace chrono_warehouse_robot
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::WarehouseRobot;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::rb::bitsim_chrono::ContactCounter;

///
/// \brief The warehouse of bitrl::envs::pomdp::WarehouseRobot, built in Project Chrono, with
/// bitsim's differential-drive robot in it.
///
/// The robot is a chassis on two wheels and a ball caster, each wheel driven by a simulated DC
/// motor with an encoder, and on top a lidar of 12 beams. It has three actions, held for
/// CONTROL_PERIOD seconds of simulation:
/// - 0, drive forward at SPEED;
/// - 1 and 2, turn on the spot at TURN_RATE to the left and to the right.
///
/// The motors take time to reach a speed, the wheels slip a little, and the robot that drives
/// into a shelf pushes against it, rubs along it and may stick there. Nothing in the robot
/// knows where it is: its observation is
/// - the ranges of the 12 beams of the lidar, every 30 degrees from straight behind it, with
///   noise of RANGE_NOISE, divided by MAX_RANGE: 1 is nothing in reach, 0 no valid return;
/// - its odometry over the last step, from the encoders of the wheels: the distance it drove,
///   divided by SPEED * CONTROL_PERIOD, and the angle it turned, divided by
///   TURN_RATE * CONTROL_PERIOD.
///
/// hidden_state() is [x, y, yaw], of the point halfway between the wheels, which the robot
/// turns about. Every step costs STEP_COST; reaching the goal pays 1; and each step pays the
/// metres by which it brought the robot closer to the goal on the free floor, and charges those
/// by which it took it away, as in WarehouseRobot. Unlike there, touching a shelf or a wall is a
/// crash: it costs CRASH_COST and ends the episode, with "crashed" true. A robot pressed against
/// a shelf by its motors stays there, and an episode that let it would teach nothing for most of
/// its 2000 steps. An episode also ends at the goal, or after MAX_STEPS steps, when its
/// "truncated" is true.
///
/// Every reset builds the world again, so that nothing of the last episode remains.
///
class ChronoWarehouse final
    : public bitrl::envs::EnvBase<
          bitrl::TimeStep<std::vector<real_t>>,
          bitrl::envs::ContinuousVectorStateDiscreteActionEnv<14, 3, 0, real_t>>
{
  public:
    typedef bitrl::envs::EnvBase<
        bitrl::TimeStep<std::vector<real_t>>,
        bitrl::envs::ContinuousVectorStateDiscreteActionEnv<14, 3, 0, real_t>>
        base_type;
    typedef typename base_type::time_step_type time_step_type;
    typedef typename base_type::state_type state_type;
    typedef typename base_type::action_type action_type;
    typedef state_type observation_type;
    typedef std::vector<real_t> hidden_state_type;

    static constexpr uint_t N_BEAMS = 12;
    static constexpr action_type FORWARD = 0;
    static constexpr action_type LEFT = 1;
    static constexpr action_type RIGHT = 2;

    static constexpr real_t STEP_SIZE = 0.005;     // of Chrono [s]
    static constexpr real_t CONTROL_PERIOD = 0.1;  // an action is held this long [s]
    static constexpr real_t SPEED = 0.4;           // [m/s]
    static constexpr real_t TURN_RATE = 1.5;       // [rad/s]
    static constexpr uint_t MAX_STEPS = 2000;      // 200 s
    static constexpr real_t GOAL_RADIUS = 0.4;     // [m]
    static constexpr real_t MAX_RANGE = 3.0;       // of the lidar [m]
    static constexpr real_t RANGE_NOISE = 0.05;    // [m]
    static constexpr real_t START_CLEARANCE = 0.4; // no part of the robot is nearer [m]
    static constexpr real_t STEP_COST = 0.002;
    static constexpr real_t CRASH_COST = 1.0;
    static constexpr real_t GOAL_REWARD = 1.0;

    ChronoWarehouse() : base_type("0", "ChronoWarehouse") {}

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override
    {
        base_type::make(version, make_options, reset_options);
        map_.make("v1",
                  {{"goal_radius", std::any(GOAL_RADIUS)}, {"max_range", std::any(MAX_RANGE)}}, {});

        // the robot with the lidar of bitsim, with only its lidar
        std::ifstream file(bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot_lidar.json");
        if (!file)
        {
            throw std::runtime_error("ChronoWarehouse: cannot read the robot file");
        }
        robot_file_ = nlohmann::json::parse(file);

        // The robot of the file turns about its wheels, at the back of a chassis half a metre
        // long, and its nose would sweep into the shelves at every turn. Here its chassis is
        // 0.4 m long, with the wheels 5 cm behind its middle, so that its weight rests on the
        // caster and all of it stays within 0.3 m of the point it turns on: the robot of the map,
        // with the clearance of its distance to the goal
        robot_file_["chassis"]["chassis_x"] = 0.4;
        robot_file_["left-wheel"]["pos_x"] = -0.05;
        robot_file_["right-wheel"]["pos_x"] = -0.05;
        robot_file_["caster-wheel"]["pos_x"] = 0.15;
        for (auto &[key, sensor] : robot_file_["sensors"]["sensors"].items())
        {
            sensor["enable"] = key == "lidar";
        }
        auto &lidar = robot_file_["sensors"]["sensors"]["lidar"];
        lidar["n_beams"] = N_BEAMS;
        lidar["min_range"] = 0.05;
        lidar["max_range"] = MAX_RANGE;
        lidar["range_noise"] = RANGE_NOISE;
        lidar["frame_pos"] = {-0.05, 0.0, 0.15}; // above the wheels, over the point it turns on
        this->set_version_(version);
        this->make_created_();
    }

    void close() override { base_type::close(); }

    time_step_type reset() override { return reset(this->next_reset_seed_()); }

    time_step_type reset(uint_t seed)
    {
        if (!this->is_created())
        {
            throw std::logic_error("ChronoWarehouse: call make() before reset()");
        }
        const auto &world = map_.world();
        std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
        std::uniform_real_distribution<real_t> ux(0.0, world.width());
        std::uniform_real_distribution<real_t> uy(0.0, world.height());
        std::uniform_real_distribution<real_t> uyaw(-PI, PI);
        const auto &goal = world.goal();
        real_t x = 0.0;
        real_t y = 0.0;
        do
        {
            x = ux(rng);
            y = uy(rng);
        } while (!world.is_free({x, y}, START_CLEARANCE) ||
                 std::hypot(x - goal[0], y - goal[1]) < 2.0 * GOAL_RADIUS);
        build_(x, y, uyaw(rng), seed);
        n_steps_ = 0;
        this->get_current_time_step_() =
            time_step_type(bitrl::TimeStepTp::FIRST, 0.0, observe_(0.0, 0.0));
        return this->get_current_time_step_();
    }

    time_step_type step(const action_type &action) override
    {
        if (!robot_)
        {
            throw std::logic_error("ChronoWarehouse: call reset() before step()");
        }
        if (action > RIGHT)
        {
            throw std::invalid_argument("ChronoWarehouse: the action must be 0, 1 or 2");
        }
        const auto start = hidden_state();
        const real_t before = map_.distance_to_goal(start[0], start[1]);

        robot_->set_velocity(action == FORWARD ? SPEED : 0.0,
                             action == FORWARD ? 0.0 : (action == LEFT ? TURN_RATE : -TURN_RATE));
        const uint_t n_substeps = static_cast<uint_t>(std::lround(CONTROL_PERIOD / STEP_SIZE));
        for (uint_t i = 0; i < n_substeps; ++i)
        {
            robot_->update(STEP_SIZE);
            system_->DoStepDynamics(STEP_SIZE);
        }
        ++n_steps_;

        // the odometry of the encoders
        const std::array<real_t, 2> angles = encoder_angles_();
        const real_t r = robot_->get_data().wheel_radius;
        const real_t left = r * (angles[0] - angles_[0]);
        const real_t right = r * (angles[1] - angles_[1]);
        angles_ = angles;
        const real_t driven = 0.5 * (left + right);
        const real_t turned = (right - left) / robot_->get_data().axle_length;

        const auto end = hidden_state();
        const auto &goal = map_.world().goal();
        const bool reached = std::hypot(end[0] - goal[0], end[1] - goal[1]) < GOAL_RADIUS;
        const bool crashed = !reached && contacts_->count(*system_) > 0;
        real_t reward = -STEP_COST + before - map_.distance_to_goal(end[0], end[1]);
        if (reached)
        {
            reward += GOAL_REWARD;
        }
        if (crashed)
        {
            reward -= CRASH_COST;
        }
        const bool truncated = !reached && !crashed && n_steps_ >= MAX_STEPS;
        this->get_current_time_step_() = time_step_type(
            reached || crashed || truncated ? bitrl::TimeStepTp::LAST : bitrl::TimeStepTp::MID,
            reward, observe_(driven, turned), 1.0,
            {{"truncated", std::any(truncated)},
             {"reached", std::any(reached)},
             {"crashed", std::any(crashed)}});
        return this->get_current_time_step_();
    }

    /// \brief [x, y, yaw] of the point halfway between the wheels
    hidden_state_type hidden_state() const
    {
        const auto c = robot_->axle_center();
        return {c.x(), c.y(), robot_->heading()};
    }

    /// \brief The ranges the lidar would read, without noise, if the robot were at (x, y, yaw)
    std::array<real_t, N_BEAMS> predicted_ranges(real_t x, real_t y, real_t yaw) const
    {
        std::array<real_t, N_BEAMS> ranges{};
        const real_t lx = x + lidar_ahead_ * std::cos(yaw);
        const real_t ly = y + lidar_ahead_ * std::sin(yaw);
        for (uint_t i = 0; i < N_BEAMS; ++i)
        {
            ranges[i] = map_.world().ray_cast({lx, ly}, yaw + bearings_[i], MAX_RANGE).distance;
        }
        return ranges;
    }

    const bitsim::planning::BoxWorld &world() const noexcept { return map_.world(); }
    real_t distance_to_goal(real_t x, real_t y) const { return map_.distance_to_goal(x, y); }
    uint_t n_steps() const noexcept { return n_steps_; }

  private:
    static constexpr real_t PI = 3.14159265358979323846;
    static constexpr real_t WALL_HEIGHT = 0.6;
    static constexpr real_t WALL_THICKNESS = 0.2;
    static constexpr double OBSTACLE_ENVELOPE = 0.002; // [m]

    WarehouseRobot map_; // the warehouse, and the distance to the goal on its floor
    nlohmann::json robot_file_;
    std::unique_ptr<chrono::ChSystemNSC> system_;
    std::unique_ptr<CHRONO_DiffDriveRobot> robot_;
    std::unique_ptr<ContactCounter> contacts_;
    std::array<real_t, 2> angles_{0.0, 0.0};
    std::array<real_t, N_BEAMS> bearings_{};
    real_t lidar_ahead_{0.0}; // how far ahead of the axle the lidar is [m]
    uint_t n_steps_{0};

    std::array<real_t, 2> encoder_angles_() const
    {
        return {robot_->get_motor(CHRONO_DiffDriveRobot::LEFT)->encoder_angle(),
                robot_->get_motor(CHRONO_DiffDriveRobot::RIGHT)->encoder_angle()};
    }

    // The floor, the walls, the shelves and the robot at (x, y, yaw). The shelves and the walls
    // are slippery, so that a robot that touches one can turn away from it
    void build_(real_t x, real_t y, real_t yaw, uint_t seed)
    {
        contacts_.reset();
        robot_.reset();
        system_ = std::make_unique<chrono::ChSystemNSC>();
        system_->SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -9.81));
        system_->SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);

        auto floor_material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
        floor_material->SetFriction(0.8f);
        auto wall_material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
        wall_material->SetFriction(0.1f);
        std::vector<std::shared_ptr<chrono::ChBody>> obstacles;
        // Bullet grows every shape by an envelope, a few centimetres by default, and the lidar
        // sees the grown shape: give the shelves and the walls a thin one
        const double envelope = chrono::ChCollisionModel::GetDefaultSuggestedEnvelope();
        const double margin = chrono::ChCollisionModel::GetDefaultSuggestedMargin();
        chrono::ChCollisionModel::SetDefaultSuggestedEnvelope(OBSTACLE_ENVELOPE);
        chrono::ChCollisionModel::SetDefaultSuggestedMargin(OBSTACLE_ENVELOPE);
        const auto add_box =
            [&](real_t x0, real_t y0, real_t x1, real_t y1, real_t z0, real_t z1, bool obstacle)
        {
            auto box = chrono_types::make_shared<chrono::ChBodyEasyBox>(
                x1 - x0, y1 - y0, z1 - z0, 1000.0, true, true,
                obstacle ? wall_material : floor_material);
            box->SetPos(chrono::ChVector3d((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0));
            box->SetFixed(true);
            system_->Add(box);
            if (obstacle)
            {
                obstacles.push_back(box);
            }
        };
        const auto &world = map_.world();
        const real_t w = world.width();
        const real_t h = world.height();
        const real_t t = WALL_THICKNESS;
        add_box(-1.0, -1.0, w + 1.0, h + 1.0, -0.1, 0.0, false);
        add_box(-t, -t, w + t, 0.0, 0.0, WALL_HEIGHT, true);
        add_box(-t, h, w + t, h + t, 0.0, WALL_HEIGHT, true);
        add_box(-t, 0.0, 0.0, h, 0.0, WALL_HEIGHT, true);
        add_box(w, 0.0, w + t, h, 0.0, WALL_HEIGHT, true);
        for (const auto &b : world.obstacles())
        {
            add_box(b.x0, b.y0, b.x1, b.y1, 0.0, WALL_HEIGHT, true);
        }
        chrono::ChCollisionModel::SetDefaultSuggestedEnvelope(envelope);
        chrono::ChCollisionModel::SetDefaultSuggestedMargin(margin);

        auto file = robot_file_;
        file["sensors"]["sensors"]["lidar"]["seed"] = seed;
        robot_ = std::make_unique<CHRONO_DiffDriveRobot>();
        robot_->load(file);
        robot_->add_to_sys(*system_);
        robot_->set_world_pose(x, y, yaw);
        contacts_ = std::make_unique<ContactCounter>(obstacles);

        // Chrono takes the bodies into its collision system at the first step, and until then
        // the lidar sees nothing: let the robot stand for a step
        robot_->set_velocity(0.0, 0.0);
        const uint_t n_substeps = static_cast<uint_t>(std::lround(CONTROL_PERIOD / STEP_SIZE));
        for (uint_t i = 0; i < n_substeps; ++i)
        {
            robot_->update(STEP_SIZE);
            system_->DoStepDynamics(STEP_SIZE);
        }
        angles_ = encoder_angles_();

        // where the lidar is and where its beams point, relative to the axle and the heading
        const auto lidar = robot_->get_lidar();
        const auto bearings = lidar->bearings();
        std::copy(bearings.begin(), bearings.end(), bearings_.begin());
        const auto &mount = robot_->get_chassis()->GetFrameRefToAbs();
        const auto &p = lidar->lidar_backend()->position();
        const auto at = mount.TransformPointLocalToParent(chrono::ChVector3d(p[0], p[1], p[2]));
        const auto axle = robot_->axle_center();
        const real_t heading = robot_->heading();
        lidar_ahead_ =
            (at.x() - axle.x()) * std::cos(heading) + (at.y() - axle.y()) * std::sin(heading);
    }

    state_type observe_(real_t driven, real_t turned)
    {
        const auto &ranges = robot_->get_lidar()->read_values();
        state_type o;
        o.reserve(N_BEAMS + 2);
        for (const real_t r : ranges)
        {
            o.push_back(r / MAX_RANGE);
        }
        o.push_back(driven / (SPEED * CONTROL_PERIOD));
        o.push_back(turned / (TURN_RATE * CONTROL_PERIOD));
        return o;
    }
};

} // namespace chrono_warehouse_robot

#endif // CHRONO_WAREHOUSE_ROBOT_CHRONO_WAREHOUSE_H
