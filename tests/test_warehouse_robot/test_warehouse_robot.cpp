#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/envs/pomdp/warehouse_robot.h"

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::WarehouseRobot;

const real_t PI = 3.14159265358979323846;

WarehouseRobot made(uint_t max_steps = 300)
{
    WarehouseRobot env;
    env.make("v1", {{"max_steps", std::any(max_steps)}}, {});
    return env;
}

real_t angle_difference(real_t a, real_t b) { return std::atan2(std::sin(a - b), std::cos(a - b)); }

static_assert(bitrl::envs::pomdp::partially_observable_env_concept<WarehouseRobot>);

} // namespace

TEST(TestWarehouseRobot, AnEpisodeStartsAnywhereFreeAndTheSeedSaysWhere)
{
    auto env = made();
    const auto &goal = env.world().goal();
    for (uint_t seed = 0; seed < 50; ++seed)
    {
        const auto step = env.reset(seed);
        const auto &o = step.observation();
        ASSERT_EQ(o.size(), WarehouseRobot::N_BEAMS + 2);
        for (uint_t i = 0; i < WarehouseRobot::N_BEAMS; ++i)
        {
            EXPECT_GE(o[i], 0.0);
            EXPECT_LE(o[i], 1.0);
        }
        EXPECT_EQ(o[WarehouseRobot::N_BEAMS], 0.0);
        EXPECT_EQ(o[WarehouseRobot::N_BEAMS + 1], 0.0);
        const auto s = env.hidden_state();
        ASSERT_EQ(s.size(), 3u);
        EXPECT_TRUE(env.world().is_free({s[0], s[1]}));
        EXPECT_GE(std::hypot(s[0] - goal[0], s[1] - goal[1]), 2.0 * env.goal_radius());
    }
    env.reset(3);
    const auto first = env.hidden_state();
    env.reset(4);
    EXPECT_NE(env.hidden_state(), first);
    env.reset(3);
    EXPECT_EQ(env.hidden_state(), first);
}

TEST(TestWarehouseRobot, TheBeamsAreTheMapsRangesWithNoise)
{
    auto env = made();
    for (uint_t seed = 0; seed < 20; ++seed)
    {
        const auto o = env.reset(seed).observation();
        const auto s = env.hidden_state();
        const auto predicted = env.predicted_ranges(s[0], s[1], s[2]);
        for (uint_t i = 0; i < WarehouseRobot::N_BEAMS; ++i)
        {
            // 5 standard deviations, or the clamp at the reach
            EXPECT_NEAR(o[i] * env.max_range(), predicted[i], 5.0 * env.range_noise());
        }
    }
}

TEST(TestWarehouseRobot, TurnsAndDrivesAsTheOdometrySays)
{
    auto env = made();
    env.reset(1);
    auto before = env.hidden_state();
    auto step = env.step(WarehouseRobot::LEFT);
    auto after = env.hidden_state();
    EXPECT_NEAR(angle_difference(after[2], before[2]), env.turn(), 0.25 * env.turn());
    EXPECT_EQ(after[0], before[0]);
    EXPECT_EQ(after[1], before[1]);
    EXPECT_NEAR(step.observation()[WarehouseRobot::N_BEAMS + 1], 1.0, 0.25);
    EXPECT_EQ(step.observation()[WarehouseRobot::N_BEAMS], 0.0);

    before = after;
    env.step(WarehouseRobot::RIGHT);
    EXPECT_NEAR(angle_difference(env.hidden_state()[2], before[2]), -env.turn(), 0.25 * env.turn());

    // drive until a drive goes through, or into a wall
    for (int i = 0; i < 100; ++i)
    {
        before = env.hidden_state();
        step = env.step(WarehouseRobot::FORWARD);
        after = env.hidden_state();
        const real_t moved = std::hypot(after[0] - before[0], after[1] - before[1]);
        if (moved > 0.0)
        {
            EXPECT_NEAR(moved, env.step_length(), 0.25 * env.step_length());
            EXPECT_NEAR(step.observation()[WarehouseRobot::N_BEAMS] * env.step_length(), moved,
                        0.25 * env.step_length());
            EXPECT_EQ(step.observation()[WarehouseRobot::N_BEAMS + 1], 0.0);
            return;
        }
    }
    FAIL() << "the robot never moved";
}

TEST(TestWarehouseRobot, ADriveIntoAWallDoesNotHappenAndCosts)
{
    auto env = made();
    env.reset(2);
    for (int i = 0; i < 200; ++i)
    {
        const auto before = env.hidden_state();
        const auto step = env.step(WarehouseRobot::FORWARD);
        if (env.hidden_state() == before)
        {
            // stayed: no progress to shape the reward, the cost of the step and of the bump
            EXPECT_NEAR(step.reward(), -0.11, 1e-12);
            EXPECT_EQ(step.observation()[WarehouseRobot::N_BEAMS], 0.0);
            return;
        }
    }
    FAIL() << "the robot drove 200 steps without meeting a wall";
}

TEST(TestWarehouseRobot, TheDistanceToTheGoalGoesRoundTheWall)
{
    auto env = made();
    const auto &goal = env.world().goal();
    EXPECT_NEAR(env.distance_to_goal(goal[0], goal[1]), 0.0, 0.1);
    // from the start, in the first room, the way is through the door: longer than the straight
    // line, but not by much
    const auto &start = env.world().start();
    const real_t straight = std::hypot(goal[0] - start[0], goal[1] - start[1]) - env.goal_radius();
    const real_t d = env.distance_to_goal(start[0], start[1]);
    EXPECT_GT(d, straight);
    EXPECT_LT(d, 1.5 * straight);
    // either side of the wall below the door, 0.8 m apart, the one on the far side of the goal
    // must go round it, by the door
    EXPECT_GT(env.distance_to_goal(3.2, 1.0) - env.distance_to_goal(4.0, 1.0), 1.5);
}

TEST(TestWarehouseRobot, ARobotThatKnowsWhereItIsGetsThere)
{
    // a controller that cheats: it reads the pose and heads down the distance to the goal
    auto env = made();
    for (uint_t seed = 0; seed < 10; ++seed)
    {
        auto step = env.reset(seed);
        real_t total = 0.0;
        bool reached = false;
        while (!step.done())
        {
            const auto s = env.hidden_state();
            // the heading, of 24, whose next drive, if free, ends closest to the goal
            real_t best_heading = s[2];
            real_t best = env.distance_to_goal(s[0], s[1]);
            for (int k = 0; k < 24; ++k)
            {
                const real_t h = 2.0 * PI * k / 24.0;
                const real_t x = s[0] + env.step_length() * std::cos(h);
                const real_t y = s[1] + env.step_length() * std::sin(h);
                // with 5 cm to spare, as the drive does not go quite where it is pointed
                if (!env.world().is_free({x, y}, env.world().robot_radius() + 0.05))
                {
                    continue;
                }
                const real_t d = env.distance_to_goal(x, y);
                if (d < best)
                {
                    best = d;
                    best_heading = h;
                }
            }
            const real_t error = angle_difference(best_heading, s[2]);
            const auto action = std::abs(error) < 0.5 * env.turn()
                                    ? WarehouseRobot::FORWARD
                                    : (error > 0.0 ? WarehouseRobot::LEFT : WarehouseRobot::RIGHT);
            step = env.step(action);
            total += step.reward();
            reached = std::any_cast<bool>(step.info().at("reached"));
        }
        EXPECT_TRUE(reached) << "seed " << seed;
        EXPECT_FALSE(std::any_cast<bool>(step.info().at("truncated")));
        // the reward of the goal, less the costs, plus the shaping: about the distance it started
        // from
        EXPECT_GT(total, 1.0);
    }
}

TEST(TestWarehouseRobot, AnEpisodeIsCutAfterMaxSteps)
{
    auto env = made(5);
    env.reset(0);
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_FALSE(env.step(WarehouseRobot::LEFT).done());
    }
    const auto step = env.step(WarehouseRobot::LEFT);
    EXPECT_TRUE(step.done());
    EXPECT_TRUE(std::any_cast<bool>(step.info().at("truncated")));
    EXPECT_FALSE(std::any_cast<bool>(step.info().at("reached")));
}

TEST(TestWarehouseRobot, Throws)
{
    WarehouseRobot env;
    EXPECT_THROW(env.reset(0), std::logic_error);
    EXPECT_THROW(env.step(0), std::logic_error);
    EXPECT_THROW(env.make("v1", {{"step_length", std::any(real_t{-1.0})}}, {}),
                 std::invalid_argument);
    auto ok = made();
    ok.reset(0);
    EXPECT_THROW(ok.step(3), std::invalid_argument);
}
