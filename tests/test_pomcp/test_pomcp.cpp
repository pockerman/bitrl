#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/hallway.h"
#include "bitrl/envs/pomdp/t_maze.h"
#include "bitrl/envs/pomdp/tiger.h"
#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"
#include "bitrl/rl/algorithms/pomdp/pomcp.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <any>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using namespace bitrl::envs::pomdp;
using namespace bitrl::rl::algos::pomdp;

template <typename Env> Env made(const std::unordered_map<std::string, std::any> &options = {})
{
    Env env;
    env.make("v0", options, {});
    return env;
}

// the tiger's returns go from -100 to 10
POMCPConfig tiger_config(uint_t n_simulations = 2000)
{
    POMCPConfig c;
    c.n_simulations = n_simulations;
    c.exploration = 110.0;
    c.gamma = 0.95;
    c.max_depth = 60;
    return c;
}

// A rollout that always listens. It knows nothing about where the tiger is, but random rollouts
// open a door two times in three, and their returns, around -600, drown the difference between
// listening and opening
struct ListenRollout
{
    template <typename Env> uint_t operator()(const Env &, std::mt19937 &) const
    {
        return Tiger::LISTEN;
    }
};

real_t share_left(const std::vector<uint_t> &particles)
{
    return static_cast<real_t>(std::count(particles.begin(), particles.end(), Tiger::TIGER_LEFT)) /
           static_cast<real_t>(particles.size());
}

} // namespace

TEST(TestPOMCP, TheParticlesFollowBayesRule)
{
    auto env = made<Tiger>();
    POMCP<Tiger> pomcp(tiger_config(200));
    pomcp.start(env, Tiger::NOTHING);
    ASSERT_EQ(pomcp.particles().size(), 1000u);
    EXPECT_NEAR(share_left(pomcp.particles()), 0.5, 0.05);

    DiscreteBelief b(env.model());
    b.start(Tiger::NOTHING);
    for (int i = 0; i < 2; ++i)
    {
        pomcp.plan();
        pomcp.update(Tiger::LISTEN, Tiger::HEAR_LEFT);
        b.update(Tiger::LISTEN, Tiger::HEAR_LEFT);
        ASSERT_EQ(pomcp.particles().size(), 1000u);
        EXPECT_NEAR(share_left(pomcp.particles()), b[Tiger::TIGER_LEFT], 0.04);
    }
}

TEST(TestPOMCP, ListensWhileUnsureAndKnowsTheSafeDoor)
{
    auto env = made<Tiger>();
    for (uint_t seed = 0; seed < 5; ++seed)
    {
        auto config = tiger_config();
        config.exploration = 10.0;
        config.seed = seed;
        POMCP<Tiger, ListenRollout> pomcp(config);
        pomcp.start(env, Tiger::NOTHING);
        // at the uniform belief, listen
        EXPECT_EQ(pomcp.plan(), Tiger::LISTEN) << "seed " << seed;
        pomcp.update(Tiger::LISTEN, Tiger::HEAR_LEFT);
        // at 0.85, listen again
        EXPECT_EQ(pomcp.plan(), Tiger::LISTEN) << "seed " << seed;
        pomcp.update(Tiger::LISTEN, Tiger::HEAR_LEFT);
        // After hearing the tiger left three times, at 0.994, opening the right door is best,
        // but only a little better than listening once more: plain UCT may have left it
        // undervisited after a few unlucky simulations, so whether POMCP opens depends on the
        // seed. It does know the right door from the wrong one
        pomcp.plan();
        pomcp.update(Tiger::LISTEN, Tiger::HEAR_LEFT);
        pomcp.plan();

        const auto stats = pomcp.action_stats();
        ASSERT_EQ(stats.size(), 3u);
        uint_t visits = 0;
        for (const auto &s : stats)
        {
            visits += s.visits;
        }
        // the root counts the simulation that only added its actions as a visit too
        EXPECT_GE(pomcp.root_visits(), visits);
        EXPECT_GT(stats[Tiger::OPEN_RIGHT].value, stats[Tiger::OPEN_LEFT].value);
    }
}

TEST(TestPOMCP, TheSameSeedGivesTheSameSearch)
{
    auto env = made<Tiger>();
    auto run = [&]()
    {
        POMCP<Tiger> pomcp(tiger_config(500));
        pomcp.start(env, Tiger::NOTHING);
        pomcp.plan();
        pomcp.update(Tiger::LISTEN, Tiger::HEAR_RIGHT);
        pomcp.plan();
        return std::make_pair(pomcp.particles(), pomcp.action_stats());
    };
    const auto [p1, s1] = run();
    const auto [p2, s2] = run();
    EXPECT_EQ(p1, p2);
    ASSERT_EQ(s1.size(), s2.size());
    for (std::size_t a = 0; a < s1.size(); ++a)
    {
        EXPECT_EQ(s1[a].visits, s2[a].visits);
        EXPECT_DOUBLE_EQ(s1[a].value, s2[a].value);
    }
}

TEST(TestPOMCP, RemembersTheSignOfTheTMaze)
{
    auto env = made<TMaze>({{"length", uint_t(4)}});
    POMCPConfig c;
    c.n_simulations = 2000;
    c.exploration = 4.0;
    c.gamma = 0.98;
    c.max_depth = 20;
    for (uint_t seed = 0; seed < 4; ++seed)
    {
        auto step = env.reset(seed);
        POMCP<TMaze> pomcp(c);
        pomcp.start(env, step.observation());
        real_t g = 0.0;
        while (!step.done())
        {
            const auto a = pomcp.plan();
            step = env.step(a);
            g += step.reward();
            if (!step.done())
            {
                pomcp.update(a, step.observation());
            }
        }
        EXPECT_DOUBLE_EQ(g, TMaze::GOAL_REWARD) << "seed " << seed;
        EXPECT_EQ(env.n_steps(), 5u) << "seed " << seed;
    }
}

TEST(TestPOMCP, ReachesTheGoalOfTheHallway)
{
    auto env = made<Hallway>();
    POMCPConfig c;
    c.n_simulations = 1000;
    c.exploration = 1.0;
    uint_t reached = 0;
    for (uint_t seed = 0; seed < 10; ++seed)
    {
        auto step = env.reset(seed);
        POMCP<Hallway> pomcp(c);
        pomcp.start(env, step.observation());
        while (!step.done())
        {
            const auto a = pomcp.plan();
            step = env.step(a);
            if (!step.done())
            {
                pomcp.update(a, step.observation());
            }
        }
        reached += env.model().is_terminal(env.hidden_state()) ? 1 : 0;
    }
    EXPECT_EQ(reached, 10u);
}

TEST(TestPOMCP, Throws)
{
    POMCPConfig zero;
    zero.n_simulations = 0;
    EXPECT_THROW(POMCP<Tiger>{zero}, std::invalid_argument);
    POMCPConfig gamma;
    gamma.gamma = 1.5;
    EXPECT_THROW(POMCP<Tiger>{gamma}, std::invalid_argument);

    POMCP<Tiger> pomcp(tiger_config(100));
    EXPECT_THROW(pomcp.plan(), std::logic_error);
    EXPECT_THROW(pomcp.update(Tiger::LISTEN, Tiger::HEAR_LEFT), std::logic_error);
    EXPECT_THROW(pomcp.particles(), std::logic_error);

    auto env = made<Tiger>();
    // the tiger never gives an observation of hearing at the start
    EXPECT_THROW(pomcp.start(env, Tiger::HEAR_LEFT), std::runtime_error);
    pomcp.start(env, Tiger::NOTHING);
    EXPECT_THROW(pomcp.update(3, Tiger::NOTHING), std::invalid_argument);
    // listening never gives NOTHING
    EXPECT_THROW(pomcp.update(Tiger::LISTEN, Tiger::NOTHING), std::runtime_error);
}
