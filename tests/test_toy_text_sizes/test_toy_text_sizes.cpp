// The numbers of states and actions of the toy text environments must be
// those of Gymnasium's, since the tabular solvers size their tables with them.
// They are known without the server, so this needs none.
#include "bitrl/envs/env_types.h"
#include "bitrl/envs/gdrl/gym_walk.h"
#include "bitrl/envs/gymnasium/toy_text/black_jack_env.h"
#include "bitrl/envs/gymnasium/toy_text/cliff_world_env.h"
#include "bitrl/envs/gymnasium/toy_text/frozen_lake_env.h"
#include "bitrl/envs/gymnasium/toy_text/taxi_env.h"
#include "bitrl/network/rest_rl_env_client.h"

#include <gtest/gtest.h>

#include <set>

namespace
{
using namespace bitrl::envs::gymnasium;
bitrl::network::RESTRLEnvClient server("http://0.0.0.0:8001/api/v1", false);
} // namespace

TEST(TestToyTextSizes, FrozenLake)
{
    // 4 actions: left, down, right, up
    EXPECT_EQ(FrozenLake<4>(server).n_states(), 16u);
    EXPECT_EQ(FrozenLake<4>(server).n_actions(), 4u);
    EXPECT_EQ(FrozenLake<8>(server).n_states(), 64u);
    EXPECT_EQ(FrozenLake<8>(server).n_actions(), 4u);
}

TEST(TestToyTextSizes, CliffWalking)
{
    // 4 x 12 cells; up, right, down, left
    EXPECT_EQ(CliffWorld(server).n_states(), 48u);
    EXPECT_EQ(CliffWorld(server).n_actions(), 4u);
}

TEST(TestToyTextSizes, Taxi)
{
    EXPECT_EQ(Taxi(server).n_states(), 500u);
    EXPECT_EQ(Taxi(server).n_actions(), 6u);
}

TEST(TestToyTextSizes, GymWalk)
{
    // west and east
    EXPECT_EQ(bitrl::envs::gdrl::GymWalk<7>(server).n_actions(), 2u);
    EXPECT_EQ(bitrl::envs::gdrl::GymWalk<7>(server).n_states(), 7u);
}

namespace
{
// The actions that Env samples: n_actions of them, from 0 to n_actions - 1, and no other
template <typename Env> std::set<bitrl::uint_t> sampled_actions()
{
    std::set<bitrl::uint_t> actions;
    for (const auto a : Env::sample_action(42, 2000))
    {
        actions.insert(a);
    }
    for (bitrl::uint_t seed = 0; seed < 200; ++seed)
    {
        actions.insert(Env::sample_action(seed));
        actions.insert(Env::sample_action());
    }
    return actions;
}

std::set<bitrl::uint_t> zero_to(bitrl::uint_t n)
{
    std::set<bitrl::uint_t> values;
    for (bitrl::uint_t i = 0; i < n; ++i)
    {
        values.insert(i);
    }
    return values;
}
} // namespace

TEST(TestToyTextSizes, SampledActionsAreTheEnvironmentsActions)
{
    using bitrl::envs::ContinuousVectorStateDiscreteActionEnv;

    EXPECT_EQ(sampled_actions<FrozenLake<4>>(), zero_to(4));
    EXPECT_EQ(sampled_actions<CliffWorld>(), zero_to(4));
    EXPECT_EQ(sampled_actions<Taxi>(), zero_to(6));
    EXPECT_EQ(sampled_actions<BlackJack>(), zero_to(2));
    EXPECT_EQ(sampled_actions<bitrl::envs::gdrl::GymWalk<7>>(), zero_to(2));

    // CartPole's action space: push left or right
    using CartPoleSpaces = ContinuousVectorStateDiscreteActionEnv<4, 2, 0, bitrl::real_t>;
    std::set<bitrl::uint_t> cart_pole;
    for (int i = 0; i < 200; ++i)
    {
        cart_pole.insert(CartPoleSpaces::sample_action());
    }
    EXPECT_EQ(cart_pole, zero_to(2));
}
