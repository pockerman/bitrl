#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace
{

using bitrl::DynMat;
using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::expected_visits;
using bitrl::rl::irl::feature_expectations;
using bitrl::rl::irl::MaxEntIRL;
using bitrl::rl::irl::MaxEntIRLConfig;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::policy_value;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::soft_value_iteration;
using bitrl::rl::irl::start_distribution;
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

// one decision: from state 0 each of three actions ends the episode in its own state, 1, 2 or 3
struct OneStep
{
    typedef std::vector<std::tuple<real_t, uint_t, real_t, bool>> dynamics_type;

    uint_t n_states() const { return 4; }
    uint_t n_actions() const { return 3; }
    const dynamics_type &p(uint_t s, uint_t a) const
    {
        static const dynamics_type none;
        static const std::vector<dynamics_type> outcomes = {
            {{1.0, 1, 0.0, true}}, {{1.0, 2, 0.0, true}}, {{1.0, 3, 0.0, true}}};
        return s == 0 ? outcomes[a] : none;
    }
};

} // namespace

TEST(TestIRLMaxEnt, SoftValueIterationIsTheLogSumExpOfOneDecision)
{
    const OneStep env;
    const DynVec<real_t> rewards = (DynVec<real_t>(4) << 0.0, 1.0, 2.0, -1.0).finished();
    const auto soft = soft_value_iteration(env, rewards, 0.9);
    EXPECT_TRUE(soft.converged);

    const real_t z = std::exp(1.0) + std::exp(2.0) + std::exp(-1.0);
    EXPECT_NEAR(soft.values[0], std::log(z), 1e-12);
    EXPECT_NEAR(soft.policy(0, 0), std::exp(1.0) / z, 1e-12);
    EXPECT_NEAR(soft.policy(0, 1), std::exp(2.0) / z, 1e-12);
    EXPECT_NEAR(soft.policy(0, 2), std::exp(-1.0) / z, 1e-12);

    // states without outcomes are terminal: value 0, any action
    for (uint_t s = 1; s < 4; ++s)
    {
        EXPECT_DOUBLE_EQ(soft.values[s], 0.0);
        EXPECT_NEAR(soft.policy(s, 0), 1.0 / 3.0, 1e-12);
    }
}

TEST(TestIRLMaxEnt, SoftValueIterationSatisfiesItsEquationsAndBecomesHardForLargeRewards)
{
    const auto env = made(0.1);
    const real_t gamma = 0.9;
    const auto soft = soft_value_iteration(env, env.rewards(), gamma);
    ASSERT_TRUE(soft.converged);

    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        EXPECT_NEAR(soft.policy.row(s).sum(), 1.0, 1e-12);
        if (env.is_terminal(s))
        {
            continue;
        }
        real_t sum = 0.0;
        for (uint_t a = 0; a < env.n_actions(); ++a)
        {
            real_t q = 0.0;
            for (const auto &[prob, next, reward, done] : env.p(s, a))
            {
                q += prob * (env.rewards()[next] + (done ? 0.0 : gamma * soft.values[next]));
            }
            EXPECT_NEAR(soft.q_values(s, a), q, 1e-8);
            sum += std::exp(q);
        }
        EXPECT_NEAR(soft.values[s], std::log(sum), 1e-8);
    }

    // with the rewards a thousand times larger, the soft policy is as good as the best one
    const auto hard = optimal_policy(env, env.rewards(), gamma);
    const auto sharp = soft_value_iteration(env, 1000.0 * env.rewards(), gamma);
    const auto start = env.start_distribution();
    EXPECT_NEAR(policy_value(env, sharp.policy, env.rewards(), start, gamma, 48),
                policy_value(env, hard, env.rewards(), start, gamma, 48), 1e-5);
}

TEST(TestIRLMaxEnt, WithNoRewardTheSoftPolicyAvoidsTheEnd)
{
    // every step that does not end the episode earns the entropy of its choice, so with a reward
    // of 0 a state next to the goal is worth more, and the goal less, than anything else
    const auto env = made(0.0);
    const auto soft = soft_value_iteration(env, DynVec<real_t>::Zero(env.n_states()), 0.9);
    const auto next_to_goal = Grid::state(2, 2);
    const auto far = Grid::state(0, 0);
    EXPECT_LT(soft.values[next_to_goal], soft.values[far]);
    // in the cell west of the goal, going east is the least likely action
    EXPECT_LT(soft.policy(next_to_goal, Grid::EAST), soft.policy(next_to_goal, Grid::WEST));
    // no state is worth more than the entropy of every step, for ever
    EXPECT_LE(soft.values[far], std::log(4.0) / (1.0 - 0.9) + 1e-9);
    EXPECT_GT(soft.values[far], 0.9 * std::log(4.0) / (1.0 - 0.9));
}

TEST(TestIRLMaxEnt, PolicyValueAndExpectedValueDifference)
{
    const auto env = made(0.1);
    const real_t gamma = 0.95;
    const auto start = env.start_distribution();
    const auto best = optimal_policy(env, env.rewards(), gamma);
    const auto random = uniform_policy(env.n_states(), env.n_actions());

    EXPECT_NEAR(policy_value(env, random, env.rewards(), start, gamma, 48),
                expected_visits(env, random, start, gamma, 48).dot(env.rewards()), 1e-12);
    EXPECT_NEAR(expected_value_difference(env, env.rewards(), best, start, gamma, 48), 0.0, 1e-12);
    EXPECT_GT(expected_value_difference(env, env.rewards(), random, start, gamma, 48), 0.1);

    // a reward that wants the water: its best policy loses value under the true one
    const DynVec<real_t> wet = (DynVec<real_t>(4) << -0.1, -0.1, 1.0, 0.0).finished();
    const auto wet_policy =
        optimal_policy(env, (env.features() * wet.transpose()).transpose(), gamma);
    EXPECT_GT(expected_value_difference(env, env.rewards(), wet_policy, start, gamma, 48), 0.1);

    EXPECT_THROW(policy_value(env, random, DynVec<real_t>::Zero(3), start, gamma, 48),
                 std::invalid_argument);
}

TEST(TestIRLMaxEnt, RecoversTheRewardOfASoftExpert)
{
    // an expert that is exactly as noisy as MaxEnt assumes, with exact feature expectations: the
    // reward that made it is the one MaxEnt finds
    const auto env = made(0.1);
    const real_t gamma = 0.9;
    const DynVec<real_t> truth = (DynVec<real_t>(4) << -0.2, -0.6, -1.5, 2.0).finished();
    const auto expert_policy =
        soft_value_iteration(env, (env.features() * truth.transpose()).transpose(), gamma).policy;
    const auto start = env.start_distribution();
    const DynVec<real_t> mu_expert =
        expected_visits(env, expert_policy, start, gamma, 48) * env.features();

    MaxEntIRLConfig config;
    config.gamma = gamma;
    config.learning_rate = 0.5;
    config.max_iterations = 20000;
    config.tolerance = 1e-8;
    config.horizon = 48;
    const auto result = MaxEntIRL(config).fit(env, env.features(), start, mu_expert);

    EXPECT_TRUE(result.converged);
    EXPECT_TRUE(result.log_likelihoods.empty());
    EXPECT_LT((result.feature_expectations - mu_expert).norm(), 1e-7);
    // the features of a 3 by 4 grid are not all independent of the length of an episode, so
    // compare the rewards the weights give, which are what the policy depends on
    EXPECT_LT((result.policy - expert_policy).cwiseAbs().maxCoeff(), 1e-5);
}

TEST(TestIRLMaxEnt, TheLikelihoodOfTheDemonstrationsRises)
{
    auto env = made(0.1);
    const real_t gamma = 0.95;
    const auto best = optimal_policy(env, env.rewards(), gamma);
    const auto demos = record_demonstrations(
        env,
        [&best](uint_t s)
        {
            Eigen::Index a;
            best.row(s).maxCoeff(&a);
            return static_cast<uint_t>(a);
        },
        30);

    MaxEntIRLConfig config;
    config.gamma = gamma;
    config.learning_rate = 0.05;
    config.max_iterations = 50;
    config.horizon = 48;
    const MaxEntIRL maxent(config);
    const auto result = maxent.fit(env, env.features(), env.start_distribution(), demos);

    ASSERT_EQ(result.log_likelihoods.size(), 51u);
    ASSERT_EQ(result.weight_history.size(), 51u);
    ASSERT_EQ(result.gradient_norms.size(), 51u);
    EXPECT_GT(result.log_likelihoods.back(), result.log_likelihoods.front() + 1.0);
    for (std::size_t k = 1; k < result.log_likelihoods.size(); ++k)
    {
        EXPECT_GE(result.log_likelihoods[k], result.log_likelihoods[k - 1] - 1e-9) << "step " << k;
    }
    // from weights of 0 the soft policy is that of a reward of 0
    const auto zero = soft_value_iteration(env, DynVec<real_t>::Zero(env.n_states()), gamma);
    EXPECT_NEAR(result.log_likelihoods.front(), maxent.log_likelihood(zero.policy, demos), 1e-9);
    EXPECT_TRUE(result.weight_history.back().isApprox(result.weights));
    // the reward found is better than nothing for the true reward
    const auto policy = optimal_policy(env, result.rewards, gamma);
    const auto start = env.start_distribution();
    EXPECT_LT(expected_value_difference(env, env.rewards(), policy, start, gamma, 48),
              expected_value_difference(env, env.rewards(),
                                        uniform_policy(env.n_states(), env.n_actions()), start,
                                        gamma, 48));
}

TEST(TestIRLMaxEnt, RejectsBadSettingsAndSizes)
{
    MaxEntIRLConfig config;
    config.gamma = 1.0;
    EXPECT_THROW(MaxEntIRL{config}, std::invalid_argument);
    config = {};
    config.learning_rate = 0.0;
    EXPECT_THROW(MaxEntIRL{config}, std::invalid_argument);
    config = {};
    config.max_iterations = 0;
    EXPECT_THROW(MaxEntIRL{config}, std::invalid_argument);

    const auto env = made(0.1);
    const MaxEntIRL maxent;
    const auto start = env.start_distribution();
    EXPECT_THROW(maxent.fit(env, env.features(), start, DynVec<real_t>::Zero(3)),
                 std::invalid_argument);
    EXPECT_THROW(
        maxent.fit(env, env.features(), start, DynVec<real_t>::Zero(4), DynVec<real_t>::Zero(2)),
        std::invalid_argument);
    EXPECT_THROW(soft_value_iteration(env, DynVec<real_t>::Zero(5), 0.9), std::invalid_argument);
}

TEST(TestIRLMaxEnt, StartDistributionCountsWhereTheDemonstrationsBegan)
{
    bitrl::rl::irl::Demonstrations<uint_t, uint_t> demos;
    for (const auto &states : std::vector<std::vector<uint_t>>{{0, 1}, {0, 4}, {8, 9}})
    {
        bitrl::rl::irl::Trajectory<uint_t, uint_t> t;
        t.states = states;
        t.actions = {1};
        t.rewards = {0.0};
        demos.add(t);
    }
    const auto start = start_distribution(demos, 12);
    ASSERT_EQ(start.size(), 12);
    EXPECT_DOUBLE_EQ(start[0], 2.0 / 3.0);
    EXPECT_DOUBLE_EQ(start[8], 1.0 / 3.0);
    EXPECT_DOUBLE_EQ(start.sum(), 1.0);
    EXPECT_THROW(start_distribution(demos, 8), std::out_of_range);
    EXPECT_THROW(start_distribution(bitrl::rl::irl::Demonstrations<uint_t, uint_t>{}, 12),
                 std::invalid_argument);
}

TEST(TestIRLMaxEnt, FromTheDemonstrationsStartsTheExpertsCountsAreReached)
{
    // two starts and no slips: from where the demonstrations began, the expert's own policy
    // expects exactly their feature counts
    Grid env;
    env.make("v0",
             {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "S..G"})},
              {"slip", std::any(real_t{0.0})},
              {"max_steps", std::any(uint_t{48})}},
             {});
    const auto expert = optimal_policy(env, env.rewards(), 0.9);
    const auto demos = record_demonstrations(
        env,
        [&expert](uint_t s)
        {
            Eigen::Index a;
            expert.row(s).maxCoeff(&a);
            return static_cast<uint_t>(a);
        },
        7);
    const auto start = start_distribution(demos, env.n_states());
    const DynVec<real_t> expected = expected_visits(env, expert, start, 0.9, 48) * env.features();
    const auto counted = feature_expectations(demos, env.features(), 0.9);
    EXPECT_LT((expected - counted).norm(), 1.0e-10);
}

TEST(TestIRLMaxEnt, WithAPriorTheExpertsWeightsAreFinite)
{
    // the best policy of the true reward is on the edge of what policies can reach, and a soft
    // policy only reaches it with infinite weights; a prior on the weights gives a maximum
    auto env = made(0.1);
    const auto expert = optimal_policy(env, env.rewards(), 0.9);
    const auto demos = record_demonstrations(
        env,
        [&expert](uint_t s)
        {
            Eigen::Index a;
            expert.row(s).maxCoeff(&a);
            return static_cast<uint_t>(a);
        },
        20);
    MaxEntIRLConfig config;
    config.gamma = 0.9;
    config.horizon = 48;
    config.l2 = 1.0 / 20.0;
    config.max_iterations = 5000;
    const auto fit = MaxEntIRL(config).fit(env, env.features(),
                                           start_distribution(demos, env.n_states()), demos);
    EXPECT_TRUE(fit.converged);
    EXPECT_LE(fit.gradient_norms.back(), config.tolerance);
}
