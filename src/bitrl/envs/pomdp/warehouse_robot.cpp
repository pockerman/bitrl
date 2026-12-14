#include "bitrl/envs/pomdp/warehouse_robot.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

namespace
{
const real_t PI = 3.14159265358979323846;
const real_t CELL = 0.1;       // of the distance field [m]
const real_t FAR = 1.0e6;      // a cell the robot cannot be in
const real_t CLEARANCE = 0.05; // [m] beyond the robot's radius, for the distance to the goal
const real_t STEP_COST = 0.01;
const real_t BUMP_COST = 0.1;
const real_t GOAL_REWARD = 1.0;

template <typename T>
T option(const std::unordered_map<std::string, std::any> &options, const std::string &name,
         const T &value)
{
    const auto itr = options.find(name);
    return itr == options.end() ? value : std::any_cast<T>(itr->second);
}

real_t wrap(real_t a) { return std::atan2(std::sin(a), std::cos(a)); }
} // namespace

WarehouseRobot::WarehouseRobot()
    : base_type("0", "WarehouseRobot"), world_(bitsim::planning::BoxWorld::warehouse()),
      turn_(PI / 6.0)
{
}

void WarehouseRobot::make(const std::string &version,
                          const std::unordered_map<std::string, std::any> &make_options,
                          const std::unordered_map<std::string, std::any> &reset_options)
{
    base_type::make(version, make_options, reset_options);
    max_steps_ = option<uint_t>(make_options, "max_steps", 300);
    step_length_ = option<real_t>(make_options, "step_length", 0.15);
    turn_ = option<real_t>(make_options, "turn", PI / 6.0);
    goal_radius_ = option<real_t>(make_options, "goal_radius", 0.4);
    max_range_ = option<real_t>(make_options, "max_range", 3.0);
    range_noise_ = option<real_t>(make_options, "range_noise", 0.05);
    if (max_steps_ == 0 || step_length_ <= 0.0 || turn_ <= 0.0 || goal_radius_ <= 0.0 ||
        max_range_ <= 0.0 || range_noise_ < 0.0)
    {
        throw std::invalid_argument("WarehouseRobot: max_steps, step_length, turn, goal_radius "
                                    "and max_range must be positive, range_noise not negative");
    }
    compute_distance_field_();
    this->set_version_(version);
    this->make_created_();
}

void WarehouseRobot::close() { base_type::close(); }

void WarehouseRobot::compute_distance_field_()
{
    n_cols_ = static_cast<uint_t>(std::ceil(world_.width() / CELL));
    n_rows_ = static_cast<uint_t>(std::ceil(world_.height() / CELL));
    const auto index = [&](uint_t c, uint_t r) { return r * n_cols_ + c; };
    std::vector<bool> free(n_cols_ * n_rows_);
    for (uint_t r = 0; r < n_rows_; ++r)
    {
        for (uint_t c = 0; c < n_cols_; ++c)
        {
            // with room to spare: a gap the robot fits only exactly, such as the 0.5 m between
            // a shelf and a wall, it cannot drive through with noise on every drive
            free[index(c, r)] = world_.is_free({(c + 0.5) * CELL, (r + 0.5) * CELL},
                                               world_.robot_radius() + CLEARANCE);
        }
    }

    // Dijkstra from the cells within the goal, over the free cells, 8 neighbours each
    distance_field_.assign(n_cols_ * n_rows_, FAR);
    typedef std::pair<real_t, uint_t> entry;
    std::priority_queue<entry, std::vector<entry>, std::greater<entry>> queue;
    const auto &goal = world_.goal();
    for (uint_t r = 0; r < n_rows_; ++r)
    {
        for (uint_t c = 0; c < n_cols_; ++c)
        {
            const real_t d = std::hypot((c + 0.5) * CELL - goal[0], (r + 0.5) * CELL - goal[1]);
            if (free[index(c, r)] && d < goal_radius_)
            {
                distance_field_[index(c, r)] = 0.0;
                queue.push({0.0, index(c, r)});
            }
        }
    }
    while (!queue.empty())
    {
        const auto [d, i] = queue.top();
        queue.pop();
        if (d > distance_field_[i])
        {
            continue;
        }
        const int c = static_cast<int>(i % n_cols_);
        const int r = static_cast<int>(i / n_cols_);
        for (int dr = -1; dr <= 1; ++dr)
        {
            for (int dc = -1; dc <= 1; ++dc)
            {
                const int nc = c + dc;
                const int nr = r + dr;
                if ((dc == 0 && dr == 0) || nc < 0 || nr < 0 || nc >= static_cast<int>(n_cols_) ||
                    nr >= static_cast<int>(n_rows_))
                {
                    continue;
                }
                const auto j = index(static_cast<uint_t>(nc), static_cast<uint_t>(nr));
                if (!free[j])
                {
                    continue;
                }
                const real_t next = d + CELL * std::hypot(dc, dr);
                if (next < distance_field_[j])
                {
                    distance_field_[j] = next;
                    queue.push({next, j});
                }
            }
        }
    }
}

real_t WarehouseRobot::distance_to_goal(real_t x, real_t y) const
{
    // the best of the cells around: the distance of a cell and the way from (x, y) to its centre.
    // Next to a shelf the cells around may all be too close to it for the robot; then look
    // further
    const int c = static_cast<int>(std::floor(x / CELL));
    const int r = static_cast<int>(std::floor(y / CELL));
    real_t best = FAR;
    for (int reach = 1; reach <= 5 && best >= FAR; ++reach)
    {
        best = nearest_(x, y, c, r, reach);
    }
    return best;
}

real_t WarehouseRobot::nearest_(real_t x, real_t y, int c, int r, int reach) const
{
    real_t best = FAR;
    for (int dr = -reach; dr <= reach; ++dr)
    {
        for (int dc = -reach; dc <= reach; ++dc)
        {
            const int nc = c + dc;
            const int nr = r + dr;
            if (nc < 0 || nr < 0 || nc >= static_cast<int>(n_cols_) ||
                nr >= static_cast<int>(n_rows_))
            {
                continue;
            }
            const real_t field =
                distance_field_[static_cast<uint_t>(nr) * n_cols_ + static_cast<uint_t>(nc)];
            if (field >= FAR)
            {
                continue;
            }
            best = std::min(best, field + std::hypot(x - (nc + 0.5) * CELL, y - (nr + 0.5) * CELL));
        }
    }
    return best;
}

std::array<real_t, WarehouseRobot::N_BEAMS> WarehouseRobot::predicted_ranges(real_t x, real_t y,
                                                                             real_t yaw) const
{
    std::array<real_t, N_BEAMS> ranges{};
    for (uint_t i = 0; i < N_BEAMS; ++i)
    {
        const real_t angle = yaw + 2.0 * PI * static_cast<real_t>(i) / N_BEAMS;
        ranges[i] = world_.ray_cast({x, y}, angle, max_range_).distance;
    }
    return ranges;
}

WarehouseRobot::state_type WarehouseRobot::observe_(real_t measured_distance, real_t measured_turn)
{
    std::normal_distribution<real_t> noise(0.0, range_noise_);
    const auto ranges = predicted_ranges(x_, y_, yaw_);
    state_type o;
    o.reserve(N_BEAMS + 2);
    for (const real_t r : ranges)
    {
        o.push_back(std::clamp(r + noise(rng_), 0.0, max_range_) / max_range_);
    }
    o.push_back(measured_distance / step_length_);
    o.push_back(measured_turn / turn_);
    return o;
}

WarehouseRobot::time_step_type WarehouseRobot::reset() { return reset(this->next_reset_seed_()); }

WarehouseRobot::time_step_type WarehouseRobot::reset(uint_t seed)
{
    if (!this->is_created())
    {
        throw std::logic_error("WarehouseRobot: call make() before reset()");
    }
    rng_.seed(static_cast<std::mt19937::result_type>(seed));
    std::uniform_real_distribution<real_t> ux(0.0, world_.width());
    std::uniform_real_distribution<real_t> uy(0.0, world_.height());
    std::uniform_real_distribution<real_t> uyaw(-PI, PI);
    const auto &goal = world_.goal();
    // anywhere free, but not already at the goal
    do
    {
        x_ = ux(rng_);
        y_ = uy(rng_);
    } while (!world_.is_free({x_, y_}) ||
             std::hypot(x_ - goal[0], y_ - goal[1]) < 2.0 * goal_radius_);
    yaw_ = uyaw(rng_);
    n_steps_ = 0;
    this->get_current_time_step_() = time_step_type(TimeStepTp::FIRST, 0.0, observe_(0.0, 0.0));
    return this->get_current_time_step_();
}

WarehouseRobot::time_step_type WarehouseRobot::step(const action_type &action)
{
    if (!this->is_created())
    {
        throw std::logic_error("WarehouseRobot: call make() before step()");
    }
    if (action > RIGHT)
    {
        throw std::invalid_argument("WarehouseRobot: the action must be 0, 1 or 2");
    }
    std::normal_distribution<real_t> unit(0.0, 1.0);
    const real_t before = distance_to_goal(x_, y_);
    real_t reward = -STEP_COST;
    real_t moved = 0.0;
    real_t turned = 0.0;
    if (action == FORWARD)
    {
        const real_t d = step_length_ * (1.0 + DRIVE_NOISE * unit(rng_));
        const real_t heading = yaw_ + DRIVE_YAW_NOISE * unit(rng_);
        const real_t nx = x_ + d * std::cos(heading);
        const real_t ny = y_ + d * std::sin(heading);
        if (world_.is_free({nx, ny}))
        {
            x_ = nx;
            y_ = ny;
            yaw_ = wrap(heading);
            moved = d;
        }
        else
        {
            reward -= BUMP_COST;
        }
    }
    else
    {
        const real_t sign = action == LEFT ? 1.0 : -1.0;
        turned = sign * turn_ * (1.0 + TURN_NOISE * unit(rng_));
        yaw_ = wrap(yaw_ + turned);
    }
    ++n_steps_;

    // what the odometry says
    const real_t measured_distance = moved * (1.0 + ODOMETRY_NOISE * unit(rng_));
    const real_t measured_turn = turned * (1.0 + ODOMETRY_NOISE * unit(rng_));

    const real_t after = distance_to_goal(x_, y_);
    reward += before - after;
    const auto &goal = world_.goal();
    const bool reached = std::hypot(x_ - goal[0], y_ - goal[1]) < goal_radius_;
    if (reached)
    {
        reward += GOAL_REWARD;
    }
    const bool truncated = !reached && n_steps_ >= max_steps_;
    this->get_current_time_step_() =
        time_step_type(reached || truncated ? TimeStepTp::LAST : TimeStepTp::MID, reward,
                       observe_(measured_distance, measured_turn), 1.0,
                       {{"truncated", std::any(truncated)}, {"reached", std::any(reached)}});
    return this->get_current_time_step_();
}

} // namespace envs::pomdp
} // namespace bitrl
