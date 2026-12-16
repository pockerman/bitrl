#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/linear_programming_irl.h"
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
using bitrl::maths::optim::LinearProgramStatus;
using bitrl::rl::irl::LinearProgrammingIRL;
using bitrl::rl::irl::LinearProgrammingIRLConfig;
using bitrl::rl::irl::optimal_policy;

typedef FeatureGridWorld<3, 4> Grid;

const real_t GAMMA = 0.9;

// S . . .
// . w w .
// g . . G
Grid made()
{
    Grid env;
    env.make("v0", {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "g..G"})}}, {});
    return env;
}

std::vector<uint_t> expert_of(const Grid &env)
{
    const auto policy = optimal_policy(env, env.rewards(), GAMMA);
    std::vector<uint_t> actions(env.n_states());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        Eigen::Index a;
        policy.row(s).maxCoeff(&a);
        actions[s] = static_cast<uint_t>(a);
    }
    return actions;
}

// Q(s, a) of the expert's policy for the reward of entering each state, by iterating its values
DynMat<real_t> q_values(const Grid &env, const std::vector<uint_t> &expert,
                        const DynVec<real_t> &rewards)
{
    const auto q_of = [&](uint_t s, uint_t a, const DynVec<real_t> &v)
    {
        real_t q = 0.0;
        for (const auto &[p, next, r, done] : env.p(s, a))
        {
            q += p * (rewards[next] + (done ? 0.0 : GAMMA * v[next]));
        }
        return q;
    };
    DynVec<real_t> v = DynVec<real_t>::Zero(env.n_states());
    for (int sweep = 0; sweep < 2000; ++sweep)
    {
        DynVec<real_t> next(env.n_states());
        for (uint_t s = 0; s < env.n_states(); ++s)
        {
            next[s] = q_of(s, expert[s], v);
        }
        v = next;
    }
    DynMat<real_t> q(env.n_states(), env.n_actions());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        for (uint_t a = 0; a < env.n_actions(); ++a)
        {
            q(s, a) = q_of(s, a, v);
        }
    }
    return q;
}

} // namespace

TEST(TestLinearProgrammingIRL, ActionValueMatrices)
{
    const auto env = made();
    const auto expert = expert_of(env);
    const auto a = LinearProgrammingIRL::action_value_matrices(env, expert, GAMMA);
    ASSERT_EQ(a.size(), env.n_actions());
    const auto q = q_values(env, expert, env.rewards());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        for (uint_t act = 0; act < env.n_actions(); ++act)
        {
            EXPECT_NEAR(a[act].row(s).dot(env.rewards()), q(s, act), 1.0e-9);
        }
    }
}

// the reward found makes the expert's action the best in every state, within |R| <= r_max
TEST(TestLinearProgrammingIRL, ExplainsTheExpert)
{
    const auto env = made();
    const auto expert = expert_of(env);
    LinearProgrammingIRLConfig config;
    config.gamma = GAMMA;
    config.r_max = 2.0;
    const auto result = LinearProgrammingIRL(config).fit(env, expert);
    ASSERT_EQ(result.status, LinearProgramStatus::OPTIMAL);
    ASSERT_EQ(static_cast<uint_t>(result.rewards.size()), env.n_states());
    EXPECT_LE(result.rewards.cwiseAbs().maxCoeff(), 2.0 + 1.0e-9);
    EXPECT_GT(result.margin, 0.0);
    EXPECT_EQ(result.weights.size(), 0);
    const auto q = q_values(env, expert, result.rewards);
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        if (env.is_terminal(s))
        {
            continue;
        }
        for (uint_t a = 0; a < env.n_actions(); ++a)
        {
            EXPECT_GE(q(s, expert[s]), q(s, a) - 1.0e-9) << "state " << s << " action " << a;
        }
    }
}

// a large enough penalty makes the zero reward the best
TEST(TestLinearProgrammingIRL, LargePenaltyGivesZero)
{
    const auto env = made();
    LinearProgrammingIRLConfig config;
    config.gamma = GAMMA;
    config.l1 = 100.0;
    const auto result = LinearProgrammingIRL(config).fit(env, expert_of(env));
    ASSERT_EQ(result.status, LinearProgramStatus::OPTIMAL);
    EXPECT_LE(result.rewards.cwiseAbs().maxCoeff(), 1.0e-9);
    EXPECT_NEAR(result.objective, 0.0, 1.0e-9);
}

// with features, the rewards are the features times the weights, the weights within r_max
TEST(TestLinearProgrammingIRL, Features)
{
    const auto env = made();
    LinearProgrammingIRLConfig config;
    config.gamma = GAMMA;
    const auto result = LinearProgrammingIRL(config).fit(env, expert_of(env), env.features());
    ASSERT_EQ(result.status, LinearProgramStatus::OPTIMAL);
    ASSERT_EQ(static_cast<uint_t>(result.weights.size()), env.n_features());
    EXPECT_LE(result.weights.cwiseAbs().maxCoeff(), 1.0 + 1.0e-9);
    const DynVec<real_t> rewards = (env.features() * result.weights.transpose()).transpose();
    EXPECT_LE((rewards - result.rewards).cwiseAbs().maxCoeff(), 1.0e-12);
    // the goal is worth the most
    Eigen::Index best;
    result.weights.maxCoeff(&best);
    EXPECT_EQ(static_cast<uint_t>(best), Grid::GOAL);
}

TEST(TestLinearProgrammingIRL, Throws)
{
    const auto env = made();
    const auto expert = expert_of(env);
    const LinearProgrammingIRL lp;
    EXPECT_THROW(lp.fit(env, std::vector<uint_t>(3, 0)), std::invalid_argument);
    auto wrong = expert;
    wrong[0] = 4;
    EXPECT_THROW(lp.fit(env, wrong), std::invalid_argument);
    EXPECT_THROW(lp.fit(env, expert, DynMat<real_t>::Zero(3, 4)), std::invalid_argument);

    const auto with = [](auto change)
    {
        LinearProgrammingIRLConfig config;
        change(config);
        return config;
    };
    EXPECT_THROW(LinearProgrammingIRL(with([](auto &c) { c.gamma = 1.0; })), std::invalid_argument);
    EXPECT_THROW(LinearProgrammingIRL(with([](auto &c) { c.l1 = -0.1; })), std::invalid_argument);
    EXPECT_THROW(LinearProgrammingIRL(with([](auto &c) { c.r_max = 0.0; })), std::invalid_argument);
    EXPECT_THROW(LinearProgrammingIRL(with([](auto &c) { c.violation_weight = 0.5; })),
                 std::invalid_argument);
}
