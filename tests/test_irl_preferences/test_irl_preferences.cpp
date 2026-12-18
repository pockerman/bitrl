#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/preferences.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <any>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::noisy_demonstrations;
using bitrl::rl::irl::Preference;
using bitrl::rl::irl::PreferenceEnsemble;
using bitrl::rl::irl::PreferenceReward;
using bitrl::rl::irl::PreferenceRewardConfig;
using bitrl::rl::irl::ranked_pairs;
using bitrl::rl::irl::Trajectory;

typedef std::vector<real_t> state;

// segments of one-hot states of three kinds, labelled by a hidden reward (1, 0, -1)
std::vector<Preference> labelled(uint_t n, uint_t seed)
{
    std::mt19937_64 rng(seed);
    std::uniform_int_distribution<int> kind(0, 2);
    const real_t hidden[] = {1.0, 0.0, -1.0};
    std::vector<Preference> pairs;
    while (pairs.size() < n)
    {
        Preference p;
        real_t r1 = 0.0;
        real_t r2 = 0.0;
        for (int k = 0; k < 5; ++k)
        {
            const int a = kind(rng);
            const int b = kind(rng);
            state x(3, 0.0);
            state y(3, 0.0);
            x[a] = 1.0;
            y[b] = 1.0;
            p.first.push_back(x);
            p.second.push_back(y);
            r1 += hidden[a];
            r2 += hidden[b];
        }
        if (r1 == r2)
        {
            continue;
        }
        p.label = r1 > r2 ? 1.0 : 0.0;
        pairs.push_back(p);
    }
    return pairs;
}

} // namespace

// a linear reward fitted to comparisons labelled by a hidden reward orders the states as it does
TEST(TestPreferenceReward, RecoversTheOrderOfAHiddenReward)
{
    PreferenceRewardConfig config;
    config.epochs = 100;
    PreferenceReward reward(3, config);
    const auto pairs = labelled(300, 0);
    const auto losses = reward.fit(pairs);
    ASSERT_EQ(losses.size(), 100u);
    EXPECT_LT(losses.back(), losses.front());
    const auto r0 = reward.reward({1.0, 0.0, 0.0});
    const auto r1 = reward.reward({0.0, 1.0, 0.0});
    const auto r2 = reward.reward({0.0, 0.0, 1.0});
    EXPECT_GT(r0, r1);
    EXPECT_GT(r1, r2);
    EXPECT_GT(reward.accuracy(labelled(200, 1)), 0.95);
}

// the probability is the logistic function of the difference of the returns, and swapping the
// segments takes it to its complement
TEST(TestPreferenceReward, ProbabilityIsBradleyTerry)
{
    PreferenceReward reward(2);
    Preference p;
    p.first = {{1.0, 0.0}, {1.0, 0.0}};
    p.second = {{0.0, 1.0}};
    const real_t r1 = 2.0 * reward.reward({1.0, 0.0});
    const real_t r2 = reward.reward({0.0, 1.0});
    EXPECT_NEAR(reward.probability(p), 1.0 / (1.0 + std::exp(r2 - r1)), 1.0e-12);
    Preference q = p;
    std::swap(q.first, q.second);
    EXPECT_NEAR(reward.probability(p) + reward.probability(q), 1.0, 1.0e-12);
}

// with a hidden layer it still fits, and the same seed gives the same reward
TEST(TestPreferenceReward, NetworkAndSeed)
{
    PreferenceRewardConfig config;
    config.hidden = {8};
    config.epochs = 50;
    PreferenceReward a(3, config);
    PreferenceReward b(3, config);
    const auto pairs = labelled(200, 3);
    a.fit(pairs);
    b.fit(pairs);
    EXPECT_DOUBLE_EQ(a.reward({1.0, 0.0, 0.0}), b.reward({1.0, 0.0, 0.0}));
    EXPECT_GT(a.accuracy(pairs), 0.9);
}

TEST(TestPreferenceReward, Throws)
{
    PreferenceRewardConfig none;
    none.epochs = 0;
    EXPECT_THROW(PreferenceReward(0), std::invalid_argument);
    EXPECT_THROW(PreferenceReward(2, none), std::invalid_argument);
    PreferenceReward reward(2);
    EXPECT_THROW(reward.fit({}), std::invalid_argument);
    Preference empty;
    empty.first = {{1.0, 0.0}};
    EXPECT_THROW(reward.fit({empty}), std::invalid_argument);
    Preference wrong;
    wrong.first = {{1.0, 0.0, 0.0}};
    wrong.second = {{1.0, 0.0}};
    EXPECT_THROW(reward.fit({wrong}), std::invalid_argument);
    Preference label;
    label.first = {{1.0, 0.0}};
    label.second = {{1.0, 0.0}};
    label.label = 1.5;
    EXPECT_THROW(reward.fit({label}), std::invalid_argument);
    EXPECT_THROW(reward.reward({1.0}), std::invalid_argument);
}

// T-REX pairs: the better demonstration's segment is the preferred one, segments have at most the
// given length, end where their episode ends, and are the states entered
TEST(TestRankedPairs, PrefersTheBetterAndCutsAtTheEnd)
{
    Demonstrations<uint_t, uint_t> demos;
    // demonstration 0, ranked low: 30 steps through states 100...; demonstration 1, ranked high:
    // 6 steps through states 200...
    for (const auto &[first, n] : {std::pair<uint_t, uint_t>{100, 30}, {200, 6}})
    {
        Trajectory<uint_t, uint_t> t;
        for (uint_t k = 0; k <= n; ++k)
        {
            t.states.push_back(first + k);
        }
        t.actions.assign(n, 0);
        t.rewards.assign(n, 0.0);
        demos.add(t);
    }
    const auto to_vector = [](uint_t s) { return std::vector<real_t>{static_cast<real_t>(s)}; };
    const auto pairs = ranked_pairs(demos, {0.0, 1.0}, 200, 10, to_vector, 0);
    ASSERT_EQ(pairs.size(), 200u);
    uint_t first_preferred = 0;
    for (const auto &p : pairs)
    {
        const auto &better = p.label == 1.0 ? p.first : p.second;
        const auto &worse = p.label == 1.0 ? p.second : p.first;
        first_preferred += p.label == 1.0 ? 1 : 0;
        EXPECT_GE(better.front()[0], 201.0); // a state entered, not the start
        EXPECT_LT(better.front()[0], 300.0);
        EXPECT_EQ(better.size(), 6u); // the whole short episode
        EXPECT_GE(worse.front()[0], 101.0);
        EXPECT_EQ(worse.size(), 10u);
        EXPECT_LE(worse.back()[0], 130.0);
    }
    EXPECT_GT(first_preferred, 60u);
    EXPECT_LT(first_preferred, 140u);
    EXPECT_THROW(ranked_pairs(demos, {0.0}, 10, 10, to_vector), std::invalid_argument);
    EXPECT_THROW(ranked_pairs(demos, {1.0, 1.0}, 10, 10, to_vector), std::invalid_argument);
    EXPECT_THROW(ranked_pairs(demos, {0.0, 1.0}, 10, 0, to_vector), std::invalid_argument);
}

// noise 0 is the policy itself, noise 1 is random; the same seeds give the same episodes
TEST(TestNoisyDemonstrations, NoiseAndSeeds)
{
    FeatureGridWorld<3, 4> env;
    env.make("v0", {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "g..G"})}}, {});
    const auto east = [](uint_t) { return uint_t(1); };
    const auto clean = noisy_demonstrations(env, east, 0.0, 4, 3, 0, 0);
    for (uint_t i = 0; i < clean.size(); ++i)
    {
        for (const auto a : clean[i].actions)
        {
            EXPECT_EQ(a, 1u);
        }
    }
    const auto noisy = noisy_demonstrations(env, east, 1.0, 4, 3, 0, 5);
    const auto again = noisy_demonstrations(env, east, 1.0, 4, 3, 0, 5);
    uint_t other = 0;
    for (uint_t i = 0; i < noisy.size(); ++i)
    {
        EXPECT_EQ(noisy[i].actions, again[i].actions);
        for (const auto a : noisy[i].actions)
        {
            other += a != 1u ? 1 : 0;
        }
    }
    EXPECT_GT(other, 0u);
    EXPECT_THROW(noisy_demonstrations(env, east, 1.5, 4, 1), std::invalid_argument);
}

// the ensemble's reward is the mean of its members', its members differ, and it asks first about
// the comparisons they disagree on
TEST(TestPreferenceEnsemble, MeanDisagreementAndQueries)
{
    PreferenceRewardConfig config;
    config.hidden = {8};
    config.epochs = 20;
    PreferenceEnsemble ensemble(3, 3, config);
    ASSERT_EQ(ensemble.size(), 3u);
    const auto pairs = labelled(100, 4);
    ensemble.fit(pairs);
    const std::vector<real_t> x = {1.0, 0.0, 0.0};
    real_t mean = 0.0;
    for (uint_t k = 0; k < ensemble.size(); ++k)
    {
        mean += ensemble[k].reward(x) / 3.0;
    }
    EXPECT_NEAR(ensemble.reward(x), mean, 1.0e-12);
    EXPECT_NE(ensemble[0].reward(x), ensemble[1].reward(x));

    // a segment against itself: every member says 1/2, so no disagreement
    Preference same;
    same.first = {{1.0, 0.0, 0.0}};
    same.second = same.first;
    EXPECT_NEAR(ensemble.disagreement(same), 0.0, 1.0e-12);

    const auto candidates = labelled(50, 5);
    const auto chosen = ensemble.most_disputed(candidates, 5);
    ASSERT_EQ(chosen.size(), 5u);
    real_t least_chosen = 1.0;
    for (const auto &c : chosen)
    {
        least_chosen = std::min(least_chosen, ensemble.disagreement(c));
    }
    uint_t above = 0;
    for (const auto &c : candidates)
    {
        above += ensemble.disagreement(c) > least_chosen ? 1 : 0;
    }
    EXPECT_LE(above, 4u);
    EXPECT_EQ(ensemble.most_disputed(candidates, 100).size(), 50u);
    EXPECT_THROW(PreferenceEnsemble(3, 0), std::invalid_argument);
}

TEST(TestPreferenceReward, FitsOnEachDevice)
{
    const auto pairs = labelled(50, 0);
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        PreferenceRewardConfig config;
        config.epochs = 10;
        config.device = device;
        PreferenceReward reward(3, config);
        const auto losses = reward.fit(pairs);
        EXPECT_LT(losses.back(), losses.front());
        EXPECT_TRUE(std::isfinite(reward.reward({1.0, 0.0, 0.0})));
        const auto p = reward.probability(pairs.front());
        EXPECT_GT(p, 0.0);
        EXPECT_LT(p, 1.0);
    }
}
