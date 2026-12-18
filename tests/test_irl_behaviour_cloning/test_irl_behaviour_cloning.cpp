#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/behaviour_cloning.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/neural_behaviour_cloning.h"
#include "bitrl/utils/torch_device.h"

#include <cmath>
#include <gtest/gtest.h>

#include <any>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::irl::BehaviourCloning;
using bitrl::rl::irl::BehaviourCloningConfig;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::record_expert_labels;
using bitrl::rl::irl::TabularBehaviourCloning;

typedef FeatureGridWorld<3, 4> Grid;
typedef std::vector<real_t> PoleState;

// states 0..3, actions 0..2
Demonstrations<uint_t, uint_t> some_demonstrations()
{
    Demonstrations<uint_t, uint_t> d;
    d.add({{0, 1, 1, 2}, {1, 2, 2}, {0.0, 0.0, 0.0}}); // in 1: action 2 twice
    d.add({{0, 1, 3}, {1, 0}, {0.0, 0.0}});            // in 1: action 0 once
    return d;
}

uint_t pole_expert(const PoleState &s)
{
    return s[2] + 0.5 * s[3] + 0.05 * s[0] + 0.2 * s[1] > 0.0 ? 1 : 0;
}

TEST(TestTabularBehaviourCloning, CountsAndProbabilities)
{
    TabularBehaviourCloning clone(4, 3);
    clone.fit(some_demonstrations());

    EXPECT_EQ(clone.count(0, 1), 2u);
    EXPECT_EQ(clone.count(1, 2), 2u);
    EXPECT_EQ(clone.count(1, 0), 1u);
    EXPECT_EQ(clone.visits(1), 3u);
    EXPECT_TRUE(clone.visited(0));
    EXPECT_FALSE(clone.visited(2)); // reached, but no action was taken there
    EXPECT_FALSE(clone.visited(3));

    const auto p = clone.probabilities(1);
    EXPECT_DOUBLE_EQ(p[0], 1.0 / 3.0);
    EXPECT_DOUBLE_EQ(p[1], 0.0);
    EXPECT_DOUBLE_EQ(p[2], 2.0 / 3.0);
    EXPECT_EQ(clone.action(1), 2u);
    EXPECT_EQ(clone.action(0), 1u);

    // nothing to copy: uniform, and the first action
    const auto unseen = clone.probabilities(3);
    for (uint_t a = 0; a < 3; ++a)
    {
        EXPECT_DOUBLE_EQ(unseen[a], 1.0 / 3.0);
    }
    EXPECT_EQ(clone.action(3), 0u);

    // sample walks the cumulative probabilities
    EXPECT_EQ(clone.sample(1, 0.0), 0u);
    EXPECT_EQ(clone.sample(1, 0.34), 2u);
    EXPECT_EQ(clone.sample(0, 0.99), 1u);
    EXPECT_EQ(clone.sample(3, 0.5), 1u);
}

TEST(TestTabularBehaviourCloning, SmoothingFitAndAdd)
{
    TabularBehaviourCloning smoothed(4, 3, 1.0);
    smoothed.fit(some_demonstrations());
    const auto p = smoothed.probabilities(1);
    EXPECT_DOUBLE_EQ(p[0], 2.0 / 6.0);
    EXPECT_DOUBLE_EQ(p[1], 1.0 / 6.0);
    EXPECT_DOUBLE_EQ(p[2], 3.0 / 6.0);

    // add() keeps the counts, fit() starts again
    TabularBehaviourCloning clone(4, 3);
    clone.fit(some_demonstrations());
    clone.add(some_demonstrations());
    EXPECT_EQ(clone.count(1, 2), 4u);
    clone.fit(some_demonstrations());
    EXPECT_EQ(clone.count(1, 2), 2u);

    // nothing is counted from demonstrations with a state out of range
    Demonstrations<uint_t, uint_t> bad;
    bad.add({{0, 9}, {0}, {0.0}});
    bad.add({{9, 0}, {0}, {0.0}});
    EXPECT_THROW(clone.add(bad), std::out_of_range);
    EXPECT_EQ(clone.count(0, 0), 0u);
    Demonstrations<uint_t, uint_t> bad_action;
    bad_action.add({{0, 1}, {3}, {0.0}});
    EXPECT_THROW(clone.fit(bad_action), std::out_of_range);

    EXPECT_THROW(clone.probabilities(4), std::out_of_range);
    EXPECT_THROW(clone.count(0, 3), std::out_of_range);
    EXPECT_THROW(TabularBehaviourCloning(0, 3), std::invalid_argument);
    EXPECT_THROW(TabularBehaviourCloning(4, 0), std::invalid_argument);
    EXPECT_THROW(TabularBehaviourCloning(4, 3, -1.0), std::invalid_argument);
}

TEST(TestTabularBehaviourCloning, CopiesADeterministicExpert)
{
    Grid env;
    env.make("v0",
             {{"map", std::any(std::vector<std::string>{"S...", ".ww.", "g..G"})},
              {"slip", std::any(real_t(0.0))}},
             {});
    // along the top, then down
    auto expert = [](uint_t s) { return Grid::col(s) < 3 ? Grid::EAST : Grid::SOUTH; };
    TabularBehaviourCloning clone(env.n_states(), env.n_actions());
    clone.fit(record_demonstrations(env, expert, 1));
    for (const auto s : {Grid::state(0, 0), Grid::state(0, 1), Grid::state(0, 3)})
    {
        EXPECT_TRUE(clone.visited(s));
        EXPECT_EQ(clone.action(s), expert(s));
        EXPECT_DOUBLE_EQ(clone.probabilities(s)[expert(s)], 1.0);
    }
    EXPECT_FALSE(clone.visited(Grid::state(2, 0)));
}

TEST(TestRecordExpertLabels, StatesOfThePolicyActionsOfTheExpert)
{
    Grid env;
    env.make("v0",
             {{"map", std::any(std::vector<std::string>{"S...", "....", "...G"})},
              {"slip", std::any(real_t(0.0))},
              {"max_steps", std::any(uint_t(5))}},
             {});
    auto east = [](uint_t) { return Grid::EAST; };
    auto south = [](uint_t) { return Grid::SOUTH; };
    const auto labelled = record_expert_labels(env, east, south, 2, 7);
    ASSERT_EQ(labelled.size(), 2u);
    const auto &t = labelled[0];
    // it went east along the top until the episode was cut short; every label says south
    const std::vector<uint_t> states = {0, 1, 2, 3, 3, 3};
    EXPECT_EQ(t.states, states);
    for (const auto a : t.actions)
    {
        EXPECT_EQ(a, Grid::SOUTH);
    }
    EXPECT_EQ(t.rewards.size(), 5u);
}

TEST(TestBehaviourCloning, LearnsAScriptedExpert)
{
    CartPole env;
    env.make("v1", {{"max_steps", std::any(uint_t(200))}}, {});
    const auto train = record_demonstrations(env, pole_expert, 3);
    const auto test = record_demonstrations(env, pole_expert, 2, 50);

    BehaviourCloningConfig config;
    config.epochs = 30;
    config.seed = 1;
    BehaviourCloning clone(4, 2, config);
    EXPECT_FALSE(clone.is_fitted());
    EXPECT_THROW(clone.action({0.0, 0.0, 0.0, 0.0}), std::logic_error);

    const auto loss = clone.fit(train);
    EXPECT_TRUE(clone.is_fitted());
    EXPECT_EQ(clone.losses().size(), 30u);
    EXPECT_LT(loss, clone.losses().front());
    EXPECT_GT(clone.accuracy(train), 0.95);
    EXPECT_GT(clone.accuracy(test), 0.9);

    const auto p = clone.probabilities(test[0].states[0]);
    ASSERT_EQ(p.size(), 2u);
    EXPECT_NEAR(p[0] + p[1], 1.0, 1.0e-6);
    // a pole falling to the right: push right
    EXPECT_EQ(clone.action({0.0, 0.0, 0.1, 0.5}), 1u);
    EXPECT_EQ(clone.action({0.0, 0.0, -0.1, -0.5}), 0u);

    // the same data and seed give the same network
    BehaviourCloning again(4, 2, config);
    again.fit(train);
    EXPECT_EQ(again.probabilities(test[0].states[3]), clone.probabilities(test[0].states[3]));
}

TEST(TestBehaviourCloning, BadInputsThrow)
{
    EXPECT_THROW(BehaviourCloning(0, 2), std::invalid_argument);
    EXPECT_THROW(BehaviourCloning(4, 1), std::invalid_argument);
    BehaviourCloningConfig no_epochs;
    no_epochs.epochs = 0;
    EXPECT_THROW(BehaviourCloning(4, 2, no_epochs), std::invalid_argument);

    BehaviourCloning clone(4, 2);
    Demonstrations<PoleState, uint_t> empty;
    EXPECT_THROW(clone.fit(empty), std::invalid_argument);
    Demonstrations<PoleState, uint_t> wrong_size;
    wrong_size.add({{{0.0, 1.0}, {0.0, 1.0}}, {0}, {1.0}});
    EXPECT_THROW(clone.fit(wrong_size), std::invalid_argument);
    Demonstrations<PoleState, uint_t> wrong_action;
    wrong_action.add({{{0.0, 1.0, 2.0, 3.0}, {0.0, 1.0, 2.0, 3.0}}, {2}, {1.0}});
    EXPECT_THROW(clone.fit(wrong_action), std::invalid_argument);

    Demonstrations<PoleState, uint_t> one;
    one.add({{{0.0, 1.0, 2.0, 3.0}, {0.0, 1.0, 2.0, 3.0}}, {1}, {1.0}});
    clone.fit(one); // one pair: no spread to standardise by
    EXPECT_EQ(clone.action({0.0, 1.0, 2.0, 3.0}), 1u);
    EXPECT_THROW(clone.action({0.0, 1.0}), std::invalid_argument);
}

} // namespace

TEST(TestBehaviourCloning, FitsOnEachDevice)
{
    CartPole env;
    env.make("v1", {{"max_steps", std::any(uint_t(100))}}, {});
    const auto train = record_demonstrations(env, pole_expert, 2);
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        BehaviourCloningConfig config;
        config.epochs = 5;
        config.seed = 1;
        config.device = device;
        BehaviourCloning clone(4, 2, config);
        const auto loss = clone.fit(train);
        EXPECT_LT(loss, clone.losses().front());
        const auto p = clone.probabilities(train[0].states[0]);
        EXPECT_NEAR(p[0] + p[1], 1.0, 1.0e-6);
        EXPECT_GE(clone.accuracy(train), 0.0);
    }
}
