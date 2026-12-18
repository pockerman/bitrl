#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/deep_max_entropy_irl.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"
#include "bitrl/utils/torch_device.h"

#include <cmath>
#include <gtest/gtest.h>

#include <any>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitrl::DynMat;
using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::irl::DeepMaxEntIRL;
using bitrl::rl::irl::DeepMaxEntIRLConfig;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::log_likelihood;
using bitrl::rl::irl::MaxEntIRL;
using bitrl::rl::irl::MaxEntIRLConfig;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::uniform_policy;

typedef FeatureGridWorld<3, 4> Grid;

// S . . .
// . w w .
// g . . G
Grid made(real_t slip)
{
    Grid env;
    env.make("v0",
             {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "g..G"})},
              {"slip", std::any(slip)},
              {"max_steps", std::any(uint_t{48})}},
             {});
    return env;
}

// the demonstrations of the best policy of the true reward
auto expert_demonstrations(Grid &env, uint_t n)
{
    const auto best = optimal_policy(env, env.rewards(), 0.9);
    return record_demonstrations(
        env,
        [&best](uint_t s)
        {
            Eigen::Index a;
            best.row(s).maxCoeff(&a);
            return static_cast<uint_t>(a);
        },
        n);
}

DeepMaxEntIRLConfig settings(uint_t iterations)
{
    DeepMaxEntIRLConfig config;
    config.gamma = 0.9;
    config.max_iterations = iterations;
    config.horizon = 48;
    return config;
}

} // namespace

TEST(TestIRLObjective, IsTheLogLikelihoodWhenTheDynamicsAreDeterministic)
{
    // one start, no slips and episodes that end at the goal: the objective the steps ascend is the
    // discounted log-likelihood of the demonstrations, for MaxEntIRL and for DeepMaxEntIRL
    auto env = made(0.0);
    const auto demos = expert_demonstrations(env, 5);

    MaxEntIRLConfig config;
    config.gamma = 0.9;
    config.max_iterations = 20;
    config.horizon = 48;
    const auto linear = MaxEntIRL(config).fit(env, env.features(), env.start_distribution(), demos);
    ASSERT_EQ(linear.objectives.size(), linear.log_likelihoods.size());
    for (std::size_t k = 0; k < linear.objectives.size(); ++k)
    {
        EXPECT_NEAR(linear.objectives[k], linear.log_likelihoods[k], 1e-8) << "step " << k;
    }

    DeepMaxEntIRL deep(env.n_features(), settings(20));
    const auto result = deep.fit(env, env.features(), env.start_distribution(), demos);
    ASSERT_EQ(result.objectives.size(), 21u);
    for (std::size_t k = 0; k < result.objectives.size(); ++k)
    {
        EXPECT_NEAR(result.objectives[k], result.log_likelihoods[k], 1e-6) << "step " << k;
    }
    EXPECT_NEAR(result.log_likelihoods.back(), log_likelihood(result.policy, demos, 0.9), 1e-12);
}

TEST(TestIRLDeepMaxEnt, LearnsARewardThatLeadsToTheExpertsBehaviour)
{
    auto env = made(0.1);
    const auto demos = expert_demonstrations(env, 50);
    const auto start = env.start_distribution();

    // a feature a state: the network can give every state its own reward
    const DynMat<real_t> one_hot = DynMat<real_t>::Identity(env.n_states(), env.n_states());
    DeepMaxEntIRL deep(env.n_states(), settings(150));
    const auto result = deep.fit(env, one_hot, start, demos);

    EXPECT_GT(result.objectives.back(), result.objectives.front() + 1.0);
    EXPECT_LT(result.gradient_norms.back(), result.gradient_norms.front());
    const auto policy = optimal_policy(env, result.rewards, 0.9);
    const auto random = uniform_policy(env.n_states(), env.n_actions());
    const auto evd = expected_value_difference(env, env.rewards(), policy, start, 0.9, 48);
    EXPECT_LT(evd, 0.05);
    EXPECT_LT(evd, expected_value_difference(env, env.rewards(), random, start, 0.9, 48));
}

TEST(TestIRLDeepMaxEnt, RewardsOfOtherFeaturesAndTheSameSeed)
{
    auto env = made(0.1);
    const auto demos = expert_demonstrations(env, 10);
    DeepMaxEntIRL deep(env.n_features(), settings(10));
    EXPECT_FALSE(deep.is_fitted());
    EXPECT_THROW(deep.rewards(env.features()), std::logic_error);

    const auto first = deep.fit(env, env.features(), env.start_distribution(), demos);
    EXPECT_TRUE(deep.is_fitted());
    // the same seed, the same network
    const auto again = deep.fit(env, env.features(), env.start_distribution(), demos);
    EXPECT_TRUE(first.rewards.isApprox(again.rewards));
    ASSERT_EQ(first.log_likelihoods.size(), again.log_likelihoods.size());
    EXPECT_DOUBLE_EQ(first.log_likelihoods.back(), again.log_likelihoods.back());

    // the network as fitted gives the rewards of the last step
    const DynVec<real_t> by_state = deep.rewards(env.features());
    EXPECT_LT((by_state - again.rewards).cwiseAbs().maxCoeff(), 1e-12);

    // the reward of a feature vector depends on the features only, not on the state
    const DynMat<real_t> two = env.features().topRows(2);
    const DynVec<real_t> by_features = deep.rewards(two);
    ASSERT_EQ(by_features.size(), 2);
    EXPECT_NEAR(by_features[0], by_state[0], 1e-12);
    EXPECT_NEAR(by_features[1], by_state[1], 1e-12);
    // road cells have the same features, so the same reward
    EXPECT_NEAR(by_state[Grid::state(0, 1)], by_state[Grid::state(0, 2)], 1e-12);
}

TEST(TestIRLDeepMaxEnt, RejectsBadSettingsAndSizes)
{
    EXPECT_THROW(DeepMaxEntIRL(0), std::invalid_argument);
    auto config = settings(10);
    config.gamma = 1.0;
    EXPECT_THROW(DeepMaxEntIRL(4, config), std::invalid_argument);
    config = settings(0);
    EXPECT_THROW(DeepMaxEntIRL(4, config), std::invalid_argument);
    config = settings(10);
    config.reward_l2 = -0.1;
    EXPECT_THROW(DeepMaxEntIRL(4, config), std::invalid_argument);

    auto env = made(0.1);
    const auto demos = expert_demonstrations(env, 2);
    DeepMaxEntIRL deep(3, settings(5));
    EXPECT_THROW(deep.fit(env, env.features(), env.start_distribution(), demos),
                 std::invalid_argument);
    DeepMaxEntIRL right(4, settings(5));
    const DynMat<real_t> too_few = env.features().topRows(5);
    EXPECT_THROW(right.fit(env, too_few, env.start_distribution(), demos), std::invalid_argument);
}

TEST(TestIRLDeepMaxEnt, APriorOnTheRewardsKeepsThemSmall)
{
    auto env = made(0.1);
    const auto demos = expert_demonstrations(env, 20);
    DeepMaxEntIRL free(4, settings(200));
    auto config = settings(200);
    config.reward_l2 = 1.0;
    DeepMaxEntIRL held(4, config);
    const auto a = free.fit(env, env.features(), env.start_distribution(), demos);
    const auto b = held.fit(env, env.features(), env.start_distribution(), demos);
    EXPECT_LT(b.rewards.norm(), a.rewards.norm());

    // the objective is less the penalty, and the gradient less the prior's pull
    const auto last = b.objectives.size() - 1;
    EXPECT_EQ(last, 200u);
    EXPECT_NEAR(b.gradient_norms.back(), (b.expert_visits - b.visits - b.rewards).norm(), 1.0e-9);
}

TEST(TestIRLDeepMaxEnt, FitsOnEachDevice)
{
    auto env = made(0.0);
    const auto demos = expert_demonstrations(env, 5);
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        auto config = settings(5);
        config.device = device;
        DeepMaxEntIRL deep(env.n_features(), config);
        const auto result = deep.fit(env, env.features(), env.start_distribution(), demos);
        EXPECT_TRUE(result.rewards.allFinite());
        // the rewards of the last iteration are those of the fitted network
        EXPECT_TRUE(deep.rewards(env.features()).isApprox(result.rewards, 1.0e-6));
    }
}
