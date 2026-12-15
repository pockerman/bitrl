#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/apprenticeship_learning.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <random>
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
using bitrl::rl::irl::ApprenticeshipLearning;
using bitrl::rl::irl::ApprenticeshipLearningConfig;
using bitrl::rl::irl::deterministic_policy;
using bitrl::rl::irl::expected_visits;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::state_visits;
using bitrl::rl::irl::uniform_policy;

typedef FeatureGridWorld<3, 4> Grid;

// S . . .
// . w w .
// g . . G
Grid made(real_t slip, uint_t max_steps = 48)
{
    Grid env;
    env.make("v0",
             {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "g..G"})},
              {"slip", std::any(slip)},
              {"max_steps", std::any(max_steps)}},
             {});
    return env;
}

std::vector<uint_t> actions_of(const DynMat<real_t> &policy)
{
    std::vector<uint_t> actions(policy.rows());
    for (Eigen::Index s = 0; s < policy.rows(); ++s)
    {
        Eigen::Index a;
        policy.row(s).maxCoeff(&a);
        actions[s] = static_cast<uint_t>(a);
    }
    return actions;
}

TEST(TestTabularPolicies, DeterministicAndUniform)
{
    const auto p = deterministic_policy({2, 0, 1}, 3);
    ASSERT_EQ(p.rows(), 3);
    ASSERT_EQ(p.cols(), 3);
    EXPECT_DOUBLE_EQ(p(0, 2), 1.0);
    EXPECT_DOUBLE_EQ(p(1, 0), 1.0);
    EXPECT_DOUBLE_EQ(p.sum(), 3.0);
    EXPECT_THROW(deterministic_policy({3}, 3), std::invalid_argument);

    const auto u = uniform_policy(2, 4);
    EXPECT_DOUBLE_EQ(u(1, 3), 0.25);
    EXPECT_DOUBLE_EQ(u.sum(), 2.0);
}

TEST(TestExpectedVisits, AlongAFixedPath)
{
    const auto env = made(0.0);
    // east along the top, then south to the goal
    std::vector<uint_t> path(env.n_states(), Grid::EAST);
    path[Grid::state(0, 3)] = Grid::SOUTH;
    path[Grid::state(1, 3)] = Grid::SOUTH;
    const auto policy = deterministic_policy(path, env.n_actions());

    const real_t g = 0.5;
    const auto visits = expected_visits(env, policy, env.start_distribution(), g, 100);
    EXPECT_DOUBLE_EQ(visits[Grid::state(0, 0)], 0.0); // started there, never entered
    EXPECT_DOUBLE_EQ(visits[Grid::state(0, 1)], 1.0);
    EXPECT_DOUBLE_EQ(visits[Grid::state(0, 2)], g);
    EXPECT_DOUBLE_EQ(visits[Grid::state(0, 3)], g * g);
    EXPECT_DOUBLE_EQ(visits[Grid::state(1, 3)], g * g * g);
    EXPECT_DOUBLE_EQ(visits[Grid::state(2, 3)], g * g * g * g); // the goal, and then nothing
    EXPECT_DOUBLE_EQ(visits.sum(), 1.0 + g + g * g + g * g * g + g * g * g * g);

    // cut short after three steps
    const auto short_visits = expected_visits(env, policy, env.start_distribution(), g, 3);
    EXPECT_DOUBLE_EQ(short_visits[Grid::state(0, 3)], g * g);
    EXPECT_DOUBLE_EQ(short_visits[Grid::state(1, 3)], 0.0);

    EXPECT_THROW(expected_visits(env, uniform_policy(5, 4), env.start_distribution(), g, 3),
                 std::invalid_argument);
}

TEST(TestExpectedVisits, AgreesWithSampledEpisodes)
{
    auto env = made(0.2, 30);
    const auto policy = uniform_policy(env.n_states(), env.n_actions());
    const real_t g = 0.9;
    const auto exact = expected_visits(env, policy, env.start_distribution(), g, env.max_steps());

    std::mt19937_64 rng(7);
    std::uniform_int_distribution<uint_t> any_action(0, 3);
    const auto episodes = record_demonstrations(
        env, [&](uint_t) { return any_action(rng); }, 20000);
    const auto sampled = state_visits(episodes, env.n_states(), g);
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        EXPECT_NEAR(sampled[s], exact[s], 0.03 * (1.0 + exact[s])) << "state " << s;
    }
}

TEST(TestApprenticeshipLearning, BestPolicyIsValueIteration)
{
    const auto env = made(0.1);
    const ApprenticeshipLearning learner;
    const auto best = learner.best_policy(env, env.features(), env.weights());
    const auto actions = actions_of(best);
    // along the top and down the right, by the road
    EXPECT_EQ(actions[Grid::state(0, 0)], Grid::EAST);
    EXPECT_EQ(actions[Grid::state(0, 3)], Grid::SOUTH);
    EXPECT_EQ(actions[Grid::state(1, 3)], Grid::SOUTH);
    EXPECT_DOUBLE_EQ(best.sum(), static_cast<real_t>(env.n_states()));
}

TEST(TestApprenticeshipLearning, MatchesAnExactExpert)
{
    const auto env = made(0.1);
    ApprenticeshipLearningConfig config;
    config.gamma = 0.9;
    config.epsilon = 1.0e-6;
    config.max_iterations = 40;
    config.horizon = env.max_steps();
    const ApprenticeshipLearning learner(config);

    const auto start = env.start_distribution();
    const auto expert = learner.best_policy(env, env.features(), env.weights());
    const DynVec<real_t> mu_expert =
        expected_visits(env, expert, start, config.gamma, config.horizon) * env.features();

    const auto result = learner.fit(env, env.features(), start, mu_expert,
                                    uniform_policy(env.n_states(), env.n_actions()));
    ASSERT_EQ(result.policies.size(), result.feature_expectations.size());
    ASSERT_EQ(result.margins.size(), result.policies.size());
    ASSERT_EQ(result.weights.size() + 1, result.policies.size());
    ASSERT_EQ(result.mixture.size(), result.policies.size());

    // the margins never grow
    for (std::size_t k = 1; k < result.margins.size(); ++k)
    {
        EXPECT_LE(result.margins[k], result.margins[k - 1] + 1.0e-12);
    }
    EXPECT_LT(result.margins.back(), 1.0e-3);

    // the mixture is a probability, and its feature expectations are the mixture of theirs
    real_t total = 0.0;
    DynVec<real_t> mixed = DynVec<real_t>::Zero(mu_expert.size());
    for (std::size_t k = 0; k < result.policies.size(); ++k)
    {
        EXPECT_GE(result.mixture[k], 0.0);
        total += result.mixture[k];
        mixed += result.mixture[k] * result.feature_expectations[k];
    }
    EXPECT_NEAR(total, 1.0, 1.0e-12);
    EXPECT_TRUE(mixed.isApprox(result.mixture_feature_expectations, 1.0e-9));

    // under the true reward the mixture does as well as the expert, to within the margin
    const auto true_value = [&](const DynVec<real_t> &mu) { return mu.dot(env.weights()); };
    EXPECT_NEAR(true_value(result.mixture_feature_expectations), true_value(mu_expert),
                result.margins.back() * env.weights().norm() + 1.0e-9);
    const auto closest = result.closest(mu_expert);
    EXPECT_NEAR(true_value(result.feature_expectations[closest]), true_value(mu_expert), 0.05);
}

TEST(TestApprenticeshipLearning, BadInputsThrow)
{
    ApprenticeshipLearningConfig bad;
    bad.gamma = 0.0;
    EXPECT_THROW(ApprenticeshipLearning{bad}, std::invalid_argument);
    bad.gamma = 0.9;
    bad.max_iterations = 0;
    EXPECT_THROW(ApprenticeshipLearning{bad}, std::invalid_argument);

    const auto env = made(0.1);
    const ApprenticeshipLearning learner;
    EXPECT_THROW(learner.fit(env, env.features(), env.start_distribution(), DynVec<real_t>::Zero(3),
                             uniform_policy(env.n_states(), env.n_actions())),
                 std::invalid_argument);
}

} // namespace
