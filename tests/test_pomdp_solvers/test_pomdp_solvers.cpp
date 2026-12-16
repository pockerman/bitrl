#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/hallway.h"
#include "bitrl/envs/pomdp/t_maze.h"
#include "bitrl/envs/pomdp/tiger.h"
#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"
#include "bitrl/rl/algorithms/pomdp/pbvi.h"
#include "bitrl/rl/algorithms/pomdp/qmdp.h"
#include "bitrl/rl/policies/alpha_vector_policy.h"

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using namespace bitrl::envs::pomdp;
using namespace bitrl::rl::algos::pomdp;
using bitrl::rl::policies::AlphaVector;
using bitrl::rl::policies::AlphaVectorPolicy;

template <typename Env> Env made(const std::unordered_map<std::string, std::any> &options = {})
{
    Env env;
    env.make("v0", options, {});
    return env;
}

// the optimal value of the tiger at the uniform belief, with the discount 0.95, from value
// iteration on a grid of 20001 beliefs
const real_t TIGER_OPTIMUM = 19.3714;

std::vector<real_t> tiger_belief(real_t left) { return {left, 1.0 - left}; }

} // namespace

TEST(TestDiscreteBelief, BayesRuleOnTheTiger)
{
    const auto env = made<Tiger>();
    DiscreteBelief b(env.model());
    EXPECT_DOUBLE_EQ(b.start(Tiger::NOTHING), 1.0);
    EXPECT_DOUBLE_EQ(b[Tiger::TIGER_LEFT], 0.5);
    EXPECT_DOUBLE_EQ(b.entropy(), 1.0);

    EXPECT_DOUBLE_EQ(b.update(Tiger::LISTEN, Tiger::HEAR_LEFT), 0.5);
    EXPECT_NEAR(b[Tiger::TIGER_LEFT], 0.85, 1.0e-12);
    EXPECT_EQ(b.most_likely(), Tiger::TIGER_LEFT);

    // after hearing the tiger left, it is heard left again with 0.85 0.85 + 0.15 0.15
    EXPECT_NEAR(b.update(Tiger::LISTEN, Tiger::HEAR_LEFT), 0.85 * 0.85 + 0.15 * 0.15, 1.0e-12);
    EXPECT_NEAR(b[Tiger::TIGER_LEFT], 0.85 * 0.85 / (0.85 * 0.85 + 0.15 * 0.15), 1.0e-12);

    // a door puts the tiger anywhere
    b.update(Tiger::OPEN_RIGHT, Tiger::NOTHING);
    EXPECT_NEAR(b[Tiger::TIGER_LEFT], 0.5, 1.0e-12);

    EXPECT_THROW(DiscreteBelief(env.model(), {0.5}), std::invalid_argument);
    EXPECT_THROW(DiscreteBelief(env.model(), {0.5, 0.6}), std::invalid_argument);
    EXPECT_THROW(b.update(3, 0), std::out_of_range);
}

TEST(TestDiscreteBelief, AnImpossibleObservationThrowsAndKeepsTheBelief)
{
    const auto env = made<TMaze>({{"length", uint_t(3)}});
    DiscreteBelief b(env.model());
    b.start(TMaze::CUE_NORTH);
    EXPECT_DOUBLE_EQ(b[0], 1.0); // at the sign, the goal north
    EXPECT_DOUBLE_EQ(b.entropy(), 0.0);
    const auto before = b.probabilities();
    EXPECT_THROW(b.update(TMaze::EAST, TMaze::JUNCTION), std::domain_error);
    EXPECT_EQ(b.probabilities(), before);
    EXPECT_THROW(b.start(TMaze::CORRIDOR), std::domain_error);
}

TEST(TestAlphaVectorPolicy, TheLargestVectorDecides)
{
    const AlphaVectorPolicy policy({{{1.0, 0.0}, 0}, {{0.0, 1.0}, 1}, {{0.4, 0.4}, 2}});
    EXPECT_EQ(policy.action({0.9, 0.1}), 0u);
    EXPECT_EQ(policy.action({0.1, 0.9}), 1u);
    EXPECT_EQ(policy.action({0.5, 0.5}), 0u); // a tie goes to the first
    EXPECT_DOUBLE_EQ(policy.value({0.5, 0.5}), 0.5);
    EXPECT_THROW(policy.value({1.0}), std::invalid_argument);
    EXPECT_THROW(AlphaVectorPolicy(std::vector<AlphaVector>{}), std::invalid_argument);
    EXPECT_THROW(AlphaVectorPolicy({{{1.0}, 0}, {{1.0, 2.0}, 1}}), std::invalid_argument);
}

TEST(TestQMDP, TheTiger)
{
    const auto env = made<Tiger>();
    const auto r = qmdp(env.model());
    ASSERT_TRUE(r.converged);
    const uint_t n_a = 3;
    // seeing the tiger, the agent opens the treasure every step: 10 / (1 - 0.95) = 200
    EXPECT_NEAR(r.q[Tiger::TIGER_LEFT * n_a + Tiger::OPEN_RIGHT], 200.0, 1.0e-6);
    EXPECT_NEAR(r.q[Tiger::TIGER_LEFT * n_a + Tiger::LISTEN], -1.0 + 0.95 * 200.0, 1.0e-6);
    EXPECT_NEAR(r.q[Tiger::TIGER_LEFT * n_a + Tiger::OPEN_LEFT], -100.0 + 0.95 * 200.0, 1.0e-6);

    // QMDP listens while the belief is below 0.9, where opening is worth 189 too
    EXPECT_EQ(r.policy.action(tiger_belief(0.5)), Tiger::LISTEN);
    EXPECT_EQ(r.policy.action(tiger_belief(0.85)), Tiger::LISTEN);
    EXPECT_EQ(r.policy.action(tiger_belief(0.97)), Tiger::OPEN_RIGHT);
    EXPECT_EQ(r.policy.action(tiger_belief(0.03)), Tiger::OPEN_LEFT);

    // an upper bound on the value
    EXPECT_GT(r.policy.value(tiger_belief(0.5)), TIGER_OPTIMUM);
}

TEST(TestPBVI, TheTigerReachesTheOptimum)
{
    const auto env = made<Tiger>();
    const auto r = pbvi(env.model());
    const real_t v = r.policy.value(tiger_belief(0.5));
    EXPECT_NEAR(v, TIGER_OPTIMUM, 0.01);
    EXPECT_LE(v, TIGER_OPTIMUM + 1.0e-3); // a lower bound
    EXPECT_EQ(r.initial_values.size(), PBVIConfig{}.n_expansions);
    EXPECT_GT(r.beliefs.size(), 3u);

    // listen until heard twice more on one side, then open the other door
    EXPECT_EQ(r.policy.action(tiger_belief(0.5)), Tiger::LISTEN);
    EXPECT_EQ(r.policy.action(tiger_belief(0.85)), Tiger::LISTEN);
    EXPECT_EQ(r.policy.action(tiger_belief(0.9698)), Tiger::OPEN_RIGHT);
    EXPECT_EQ(r.policy.action(tiger_belief(0.0302)), Tiger::OPEN_LEFT);

    // the same seed, the same vectors
    const auto again = pbvi(env.model());
    ASSERT_EQ(again.policy.size(), r.policy.size());
    EXPECT_EQ(again.policy.vectors()[0].values, r.policy.vectors()[0].values);
}

TEST(TestPBVI, TheTMazeIsSolvedFromTheSign)
{
    auto env = made<TMaze>({{"length", uint_t(5)}});
    const auto r = pbvi(env.model());
    for (uint_t seed = 0; seed < 6; ++seed)
    {
        DiscreteBelief b(env.model());
        auto step = env.reset(seed);
        b.start(step.observation());
        real_t total = 0.0;
        while (!step.done())
        {
            const auto a = r.policy.action(b.probabilities());
            step = env.step(a);
            total += step.reward();
            b.update(a, step.observation());
        }
        EXPECT_DOUBLE_EQ(total, TMaze::GOAL_REWARD);
        EXPECT_EQ(env.n_steps(), 6u);
    }
}

TEST(TestPBVI, BelowQMDPOnTheHallway)
{
    const auto env = made<Hallway>();
    const auto p = pbvi(env.model(), {4, 30, 300, 1});
    const auto q = qmdp(env.model());
    for (const auto &b : p.beliefs)
    {
        EXPECT_LE(p.policy.value(b), q.policy.value(b) + 1.0e-9);
    }
    // the value of the initial belief only grows from round to round
    for (std::size_t i = 1; i < p.initial_values.size(); ++i)
    {
        EXPECT_GE(p.initial_values[i], p.initial_values[i - 1] - 1.0e-12);
    }
}

TEST(TestPBVI, Throws)
{
    const auto env = made<Hallway>({{"discount", real_t(1.0)}});
    EXPECT_THROW(pbvi(env.model()), std::invalid_argument);
    const auto tiger = made<Tiger>();
    EXPECT_THROW(pbvi(tiger.model(), {0, 10, 100, 1}), std::invalid_argument);
}
