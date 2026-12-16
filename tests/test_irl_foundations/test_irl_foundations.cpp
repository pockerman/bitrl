#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/algorithms/dp/value_iteration.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/linear_reward.h"

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitrl::DynMat;
using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::envs::irl::LearnedReward;
using bitrl::rl::algos::dp::ValueIteration;
using bitrl::rl::algos::dp::ValueIterationConfig;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::feature_expectations;
using bitrl::rl::irl::LinearReward;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::state_visits;
using bitrl::rl::irl::Trajectory;

typedef FeatureGridWorld<3, 4> Grid;
typedef std::unordered_map<std::string, std::any> Options;

// S . . .
// . w w .
// g . . G
const std::vector<std::string> MAP = {"S...", ".ww.", "g..G"};

Grid made(Options options = {})
{
    if (options.find("map") == options.end())
    {
        options["map"] = MAP;
    }
    Grid env;
    env.make("v0", options, {});
    return env;
}

// the value function and the greedy policy of an environment with known dynamics
template <typename Env> std::pair<DynVec<real_t>, std::vector<uint_t>> solve(Env &env)
{
    ValueIterationConfig config;
    config.gamma = 0.95;
    config.tolerance = 1.0e-10;
    ValueIteration<Env> solver(config);
    solver.actions_before_training_begins(env);
    for (uint_t sweep = 0; sweep < 10000; ++sweep)
    {
        if (solver.on_training_episode(env, sweep).stop_training)
        {
            break;
        }
    }
    const auto policy = solver.build_policy(env);
    std::vector<uint_t> actions;
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        actions.push_back(policy.on_state(s));
    }
    return {solver.value_function(), actions};
}

std::string temp_file(const std::string &name)
{
    return (std::filesystem::temp_directory_path() / name).string();
}

TEST(TestFeatureGridWorld, BadOptionsThrow)
{
    EXPECT_THROW(made({{"map", std::vector<std::string>{"S...", "...G"}}}), std::invalid_argument);
    EXPECT_THROW(made({{"map", std::vector<std::string>{"S...", ".ww", "g..G"}}}),
                 std::invalid_argument);
    EXPECT_THROW(made({{"map", std::vector<std::string>{"S...", ".wx.", "g..G"}}}),
                 std::invalid_argument);
    EXPECT_THROW(made({{"map", std::vector<std::string>{"S...", ".ww.", "g..."}}}),
                 std::invalid_argument);
    EXPECT_THROW(made({{"map", std::vector<std::string>{"....", ".ww.", "g..G"}}}),
                 std::invalid_argument);
    EXPECT_THROW(made({{"slip", real_t(1.0)}}), std::invalid_argument);
    EXPECT_THROW(made({{"slip", real_t(-0.1)}}), std::invalid_argument);
    EXPECT_THROW(made({{"weights", std::vector<real_t>{1.0, 2.0}}}), std::invalid_argument);
    EXPECT_THROW(made({{"max_steps", uint_t(0)}}), std::invalid_argument);

    Grid env;
    EXPECT_THROW(env.reset(0), std::logic_error);
    EXPECT_THROW(env.step(Grid::EAST), std::logic_error);
}

TEST(TestFeatureGridWorld, FeaturesAndRewards)
{
    const auto env = made();
    const auto &f = env.features();
    ASSERT_EQ(f.rows(), 12);
    ASSERT_EQ(f.cols(), 4);
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        EXPECT_DOUBLE_EQ(f.row(s).sum(), 1.0); // one-hot
    }
    EXPECT_DOUBLE_EQ(f(Grid::state(0, 0), Grid::ROAD), 1.0); // the start is road
    EXPECT_DOUBLE_EQ(f(Grid::state(1, 1), Grid::WATER), 1.0);
    EXPECT_DOUBLE_EQ(f(Grid::state(2, 0), Grid::GRASS), 1.0);
    EXPECT_DOUBLE_EQ(f(Grid::state(2, 3), Grid::GOAL), 1.0);

    const auto r = env.rewards();
    const auto w = Grid::default_weights();
    EXPECT_DOUBLE_EQ(r[Grid::state(0, 1)], w[Grid::ROAD]);
    EXPECT_DOUBLE_EQ(r[Grid::state(1, 2)], w[Grid::WATER]);
    EXPECT_DOUBLE_EQ(r[Grid::state(2, 0)], w[Grid::GRASS]);
    EXPECT_DOUBLE_EQ(r[Grid::state(2, 3)], w[Grid::GOAL]);

    EXPECT_TRUE(env.is_terminal(Grid::state(2, 3)));
    EXPECT_FALSE(env.is_terminal(Grid::state(0, 0)));
    EXPECT_DOUBLE_EQ(env.start_distribution()[Grid::state(0, 0)], 1.0);
    EXPECT_DOUBLE_EQ(env.start_distribution().sum(), 1.0);

    const auto weighted = made({{"weights", std::vector<real_t>{1.0, 2.0, 3.0, 4.0}}});
    EXPECT_DOUBLE_EQ(weighted.rewards()[Grid::state(1, 1)], 3.0);
}

TEST(TestFeatureGridWorld, Dynamics)
{
    const auto env = made({{"slip", real_t(0.2)}});

    // every action of every state that does not end the episode leads somewhere
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        for (uint_t a = 0; a < env.n_actions(); ++a)
        {
            const auto &outcomes = env.p(s, a);
            if (env.is_terminal(s))
            {
                EXPECT_TRUE(outcomes.empty());
                continue;
            }
            real_t total = 0.0;
            for (const auto &[prob, next, reward, done] : outcomes)
            {
                total += prob;
                EXPECT_DOUBLE_EQ(reward, env.rewards()[next]);
                EXPECT_EQ(done, env.is_terminal(next));
            }
            EXPECT_NEAR(total, 1.0, 1.0e-12);
        }
    }

    const auto prob = [&env](uint_t s, uint_t a, uint_t next)
    {
        for (const auto &[p, n, r, d] : env.p(s, a))
        {
            if (n == next)
            {
                return p;
            }
        }
        return 0.0;
    };

    // east from (0, 1): on to (0, 2), or slip north off the grid and stay, or south into water
    const auto s = Grid::state(0, 1);
    EXPECT_DOUBLE_EQ(prob(s, Grid::EAST, Grid::state(0, 2)), 0.8);
    EXPECT_DOUBLE_EQ(prob(s, Grid::EAST, s), 0.1);
    EXPECT_DOUBLE_EQ(prob(s, Grid::EAST, Grid::state(1, 1)), 0.1);

    // north from the corner: the move and the slip west both stay
    const auto corner = Grid::state(0, 0);
    EXPECT_EQ(env.p(corner, Grid::NORTH).size(), 2u);
    EXPECT_DOUBLE_EQ(prob(corner, Grid::NORTH, corner), 0.9);
    EXPECT_DOUBLE_EQ(prob(corner, Grid::NORTH, Grid::state(0, 1)), 0.1);
}

TEST(TestFeatureGridWorld, StepsFollowTheDynamics)
{
    auto env = made({{"slip", real_t(0.2)}});
    std::map<uint_t, uint_t> counts;
    const uint_t n = 20000;
    for (uint_t seed = 0; seed < n; ++seed)
    {
        env.reset(seed);
        ++counts[env.step(Grid::EAST).observation()];
    }
    for (const auto &[p, next, r, d] : env.p(Grid::state(0, 0), Grid::EAST))
    {
        EXPECT_NEAR(static_cast<real_t>(counts[next]) / n, p, 0.01);
    }
}

TEST(TestFeatureGridWorld, Episodes)
{
    auto env = made({{"slip", real_t(0.0)}, {"max_steps", uint_t(4)}});

    // east three times and south twice reach the goal
    auto step = env.reset(3);
    EXPECT_TRUE(step.first());
    EXPECT_EQ(step.observation(), Grid::state(0, 0));
    const std::vector<uint_t> path = {Grid::EAST, Grid::EAST, Grid::EAST, Grid::SOUTH};
    for (const auto a : path)
    {
        step = env.step(a);
        EXPECT_DOUBLE_EQ(step.reward(), env.rewards()[step.observation()]);
    }
    // cut short after 4 steps, one from the goal
    EXPECT_TRUE(step.last());
    EXPECT_TRUE(step.get_extra<bool>("truncated"));
    EXPECT_THROW(env.step(Grid::SOUTH), std::logic_error);

    auto longer = made({{"slip", real_t(0.0)}});
    longer.reset(3);
    for (const auto a : path)
    {
        step = longer.step(a);
        EXPECT_FALSE(step.last());
        EXPECT_EQ(step.info().count("truncated"), 0u);
    }
    step = longer.step(Grid::SOUTH);
    EXPECT_TRUE(step.last());
    EXPECT_FALSE(step.get_extra<bool>("truncated"));
    EXPECT_DOUBLE_EQ(step.reward(), Grid::default_weights()[Grid::GOAL]);
    EXPECT_THROW(longer.step(Grid::SOUTH), std::logic_error);

    longer.reset(0);
    EXPECT_THROW(longer.step(7), std::invalid_argument);
}

TEST(TestFeatureGridWorld, TheSameSeedGivesTheSameEpisode)
{
    auto env = made({{"map", std::vector<std::string>{"S...", "Sww.", "g..G"}}});
    auto run = [&env](uint_t seed)
    {
        std::vector<uint_t> seen;
        auto step = env.reset(seed);
        seen.push_back(step.observation());
        while (!step.last())
        {
            step = env.step(Grid::EAST);
            seen.push_back(step.observation());
        }
        return seen;
    };
    EXPECT_EQ(run(5), run(5));

    // both starts are drawn
    std::map<uint_t, uint_t> starts;
    for (uint_t seed = 0; seed < 100; ++seed)
    {
        ++starts[env.reset(seed).observation()];
    }
    EXPECT_EQ(starts.size(), 2u);
}

// S # . .
// . # . .
// . . . G
TEST(TestFeatureGridWorld, WallsBlockMovesAndHaveNoFeatures)
{
    auto env =
        made({{"map", std::vector<std::string>{"S#..", ".#..", "...G"}}, {"slip", real_t(0.0)}});
    const auto wall = Grid::state(0, 1);
    EXPECT_EQ(env.cell(wall), '#');
    EXPECT_DOUBLE_EQ(env.features().row(wall).sum(), 0.0);
    for (uint_t a = 0; a < env.n_actions(); ++a)
    {
        EXPECT_TRUE(env.p(wall, a).empty());
    }

    // east from the start runs into the wall and stays
    const auto &east = env.p(Grid::state(0, 0), Grid::EAST);
    ASSERT_EQ(east.size(), 1u);
    EXPECT_EQ(std::get<1>(east[0]), Grid::state(0, 0));
    EXPECT_DOUBLE_EQ(std::get<0>(east[0]), 1.0);
    env.reset(0);
    EXPECT_EQ(env.step(Grid::EAST).observation(), Grid::state(0, 0));

    // no move of any cell enters a wall
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        for (uint_t a = 0; a < env.n_actions(); ++a)
        {
            for (const auto &[prob, next, reward, done] : env.p(s, a))
            {
                EXPECT_NE(env.cell(next), '#');
            }
        }
    }

    // the way to the goal goes round the wall
    const auto [values, actions] = solve(env);
    EXPECT_EQ(actions[Grid::state(0, 0)], Grid::SOUTH);
}

TEST(TestFeatureGridWorld, ValueIterationTakesTheRoad)
{
    auto env = made({{"slip", real_t(0.0)}});
    const auto [v, policy] = solve(env);

    // along the top and down the right: road all the way, no water
    auto step = env.reset(0);
    std::vector<uint_t> visited;
    while (!step.last())
    {
        step = env.step(policy[step.observation()]);
        visited.push_back(step.observation());
    }
    const std::vector<uint_t> expected = {Grid::state(0, 1), Grid::state(0, 2), Grid::state(0, 3),
                                          Grid::state(1, 3), Grid::state(2, 3)};
    EXPECT_EQ(visited, expected);
    EXPECT_DOUBLE_EQ(v[Grid::state(2, 3)], 0.0); // the goal is worth nothing more
}

TEST(TestDemonstrations, RecordAndCount)
{
    auto env = made({{"slip", real_t(0.1)}});
    const auto [v, policy] = solve(env);
    const auto demonstrations = record_demonstrations(
        env, [&policy](uint_t s) { return policy[s]; }, 20, 100);

    ASSERT_EQ(demonstrations.size(), 20u);
    uint_t steps = 0;
    for (const auto &t : demonstrations)
    {
        ASSERT_EQ(t.states.size(), t.actions.size() + 1);
        ASSERT_EQ(t.rewards.size(), t.actions.size());
        EXPECT_EQ(t.states.front(), Grid::state(0, 0));
        EXPECT_TRUE(env.is_terminal(t.states.back()) || t.n_steps() == env.max_steps());
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            EXPECT_EQ(t.actions[i], policy[t.states[i]]);
            EXPECT_DOUBLE_EQ(t.rewards[i], env.rewards()[t.states[i + 1]]);
        }
        steps += t.n_steps();
    }
    EXPECT_EQ(demonstrations.n_steps(), steps);

    // the same seeds give the same demonstrations
    const auto again = record_demonstrations(
        env, [&policy](uint_t s) { return policy[s]; }, 20, 100);
    for (uint_t i = 0; i < 20; ++i)
    {
        EXPECT_EQ(again[i].states, demonstrations[i].states);
    }

    Demonstrations<uint_t, uint_t> bad;
    EXPECT_THROW(bad.add(Trajectory<uint_t, uint_t>{{0, 1}, {0, 1}, {0.0, 0.0}}),
                 std::invalid_argument);
    EXPECT_THROW(bad.add(Trajectory<uint_t, uint_t>{{0, 1}, {0}, {}}), std::invalid_argument);
}

TEST(TestDemonstrations, CSVRoundTrip)
{
    Demonstrations<uint_t, uint_t> demonstrations;
    demonstrations.add({{0, 1, 5}, {1, 2}, {-0.05, 1.0 / 3.0}});
    demonstrations.add({{4}, {}, {}}); // an episode that ended where it started
    demonstrations.add({{0, 1}, {1}, {-0.1}});

    const auto path = temp_file("bitrl_test_irl_demonstrations.csv");
    demonstrations.save_csv(path);
    const auto loaded = Demonstrations<uint_t, uint_t>::load_csv(path);
    ASSERT_EQ(loaded.size(), demonstrations.size());
    for (uint_t i = 0; i < loaded.size(); ++i)
    {
        EXPECT_EQ(loaded[i].states, demonstrations[i].states);
        EXPECT_EQ(loaded[i].actions, demonstrations[i].actions);
        EXPECT_EQ(loaded[i].rewards, demonstrations[i].rewards); // exactly
    }

    std::ifstream in(path);
    std::string header;
    std::getline(in, header);
    EXPECT_EQ(header, "episode,step,state,action,reward");
    std::remove(path.c_str());
}

TEST(TestDemonstrations, CSVRoundTripOfVectorStates)
{
    typedef Demonstrations<std::vector<real_t>, uint_t> Vectors;
    Vectors demonstrations;
    demonstrations.add({{{0.1, -2.5}, {1.0 / 3.0, 1.0e-12}, {7.0, 8.0}}, {0, 1}, {0.5, -0.25}});

    const auto path = temp_file("bitrl_test_irl_vector_demonstrations.csv");
    demonstrations.save_csv(path);
    const auto loaded = Vectors::load_csv(path);
    ASSERT_EQ(loaded.size(), 1u);
    EXPECT_EQ(loaded[0].states, demonstrations[0].states); // exactly
    EXPECT_EQ(loaded[0].actions, demonstrations[0].actions);

    std::ifstream in(path);
    std::string header;
    std::getline(in, header);
    EXPECT_EQ(header, "episode,step,state_0,state_1,action,reward");

    // a file of vector states is not a file of scalar ones
    EXPECT_THROW((Demonstrations<uint_t, uint_t>::load_csv(path)), std::runtime_error);
    std::remove(path.c_str());

    Vectors ragged;
    ragged.add({{{0.1, 0.2}, {0.3}}, {0}, {0.0}});
    EXPECT_THROW(ragged.save_csv(path), std::invalid_argument);
}

TEST(TestDemonstrations, BadFilesThrow)
{
    typedef Demonstrations<uint_t, uint_t> Scalars;
    EXPECT_THROW(Scalars::load_csv(temp_file("bitrl_test_irl_no_such_file.csv")),
                 std::runtime_error);

    const auto path = temp_file("bitrl_test_irl_bad.csv");
    const auto with = [&path](const std::string &text)
    {
        std::ofstream(path) << text;
        return path;
    };
    // no last state
    EXPECT_THROW(Scalars::load_csv(with("episode,step,state,action,reward\n0,0,1,2,0.5\n")),
                 std::runtime_error);
    // steps out of order
    EXPECT_THROW(
        Scalars::load_csv(with("episode,step,state,action,reward\n0,0,1,2,0.5\n0,2,3,,\n")),
        std::runtime_error);
    // not a number
    EXPECT_THROW(Scalars::load_csv(with("episode,step,state,action,reward\n0,0,x,,\n")),
                 std::runtime_error);
    // other columns
    EXPECT_THROW(Scalars::load_csv(with("a,b,c\n")), std::runtime_error);
    std::remove(path.c_str());
}

TEST(TestLinearReward, Rewards)
{
    DynVec<real_t> w(3);
    w << 1.0, -2.0, 0.5;
    LinearReward reward(w);
    EXPECT_EQ(reward.n_features(), 3u);

    DynVec<real_t> phi(3);
    phi << 2.0, 1.0, 4.0;
    EXPECT_DOUBLE_EQ(reward(phi), 2.0);

    DynMat<real_t> features(2, 3);
    features << 2.0, 1.0, 4.0, 0.0, 1.0, 0.0;
    const auto r = reward.rewards(features);
    EXPECT_DOUBLE_EQ(r[0], 2.0);
    EXPECT_DOUBLE_EQ(r[1], -2.0);

    EXPECT_THROW(reward(DynVec<real_t>::Zero(2)), std::invalid_argument);
    EXPECT_THROW(reward.set_weights(DynVec<real_t>::Zero(4)), std::invalid_argument);
    EXPECT_DOUBLE_EQ(LinearReward(4).weights().norm(), 0.0);
}

TEST(TestLinearReward, FeatureExpectationsAndVisits)
{
    // three states with features (1, 0), (0, 1), (1, 1)
    DynMat<real_t> features(3, 2);
    features << 1.0, 0.0, 0.0, 1.0, 1.0, 1.0;

    Demonstrations<uint_t, uint_t> demonstrations;
    demonstrations.add({{0, 1, 2}, {0, 0}, {0.0, 0.0}}); // enters 1, then 2
    demonstrations.add({{0, 2}, {0}, {0.0}});            // enters 2

    // (phi(1) + 0.5 phi(2) + phi(2)) / 2
    const auto mu = feature_expectations(demonstrations, features, 0.5);
    ASSERT_EQ(mu.size(), 2);
    EXPECT_DOUBLE_EQ(mu[0], 0.75);
    EXPECT_DOUBLE_EQ(mu[1], 1.25);

    // the same with a function of the state
    const auto from_function = feature_expectations(
        demonstrations, [&features](const uint_t &s) -> DynVec<real_t> { return features.row(s); },
        0.5);
    EXPECT_TRUE(from_function.isApprox(mu));

    const auto visits = state_visits(demonstrations, 3, 0.5);
    EXPECT_DOUBLE_EQ(visits[0], 0.0); // the start is not entered
    EXPECT_DOUBLE_EQ(visits[1], 0.5);
    EXPECT_DOUBLE_EQ(visits[2], 0.75);

    // with one-hot features the feature expectations are the visits
    const DynMat<real_t> one_hot = DynMat<real_t>::Identity(3, 3);
    EXPECT_TRUE(feature_expectations(demonstrations, one_hot, 0.5).isApprox(visits));

    // the expected return of a linear reward is w . mu
    DynVec<real_t> w(2);
    w << 2.0, -1.0;
    const auto r = LinearReward(w).rewards(features);
    const real_t expected = (r[1] + 0.5 * r[2] + r[2]) / 2.0;
    EXPECT_DOUBLE_EQ(w.dot(mu), expected);

    EXPECT_THROW(feature_expectations(Demonstrations<uint_t, uint_t>(), features, 0.5),
                 std::invalid_argument);
    EXPECT_THROW(state_visits(demonstrations, 2), std::out_of_range);
}

TEST(TestLearnedReward, ReplacesTheRewardOfStepsAndDynamics)
{
    auto env = made({{"slip", real_t(0.0)}});
    const DynVec<real_t> learned = DynVec<real_t>::LinSpaced(12, 0.0, 11.0); // state s pays s
    LearnedReward wrapped(env, [&learned](uint_t s_next) { return learned[s_next]; });

    auto step = wrapped.reset(0);
    EXPECT_EQ(step.observation(), Grid::state(0, 0));
    step = wrapped.step(Grid::EAST);
    EXPECT_DOUBLE_EQ(step.reward(), 1.0);
    EXPECT_DOUBLE_EQ(wrapped.last_true_reward(), Grid::default_weights()[Grid::ROAD]);
    step = wrapped.step(Grid::SOUTH); // into water
    EXPECT_DOUBLE_EQ(step.reward(), 5.0);
    EXPECT_DOUBLE_EQ(wrapped.last_true_reward(), Grid::default_weights()[Grid::WATER]);

    for (uint_t s = 0; s < wrapped.n_states(); ++s)
    {
        for (uint_t a = 0; a < wrapped.n_actions(); ++a)
        {
            const auto outcomes = wrapped.p(s, a);
            ASSERT_EQ(outcomes.size(), env.p(s, a).size());
            for (const auto &[p, next, r, done] : outcomes)
            {
                EXPECT_DOUBLE_EQ(r, learned[next]);
            }
        }
    }

    // a reward of the whole step
    LearnedReward of_step(env, [](uint_t s, uint_t a, uint_t s_next)
                          { return 100.0 * s + 10.0 * a + s_next; });
    of_step.reset(0);
    EXPECT_DOUBLE_EQ(of_step.step(Grid::EAST).reward(), 10.0 * Grid::EAST + 1.0);
    EXPECT_DOUBLE_EQ(of_step.step(Grid::EAST).reward(), 100.0 + 10.0 * Grid::EAST + 2.0);
}

TEST(TestLearnedReward, ValueIterationSolvesTheLearnedReward)
{
    auto env = made({{"slip", real_t(0.1)}});
    const auto [v_true, policy_true] = solve(env);

    // the true reward rebuilt from its weights gives the same solution
    LinearReward reward(env.weights());
    const auto &features = env.features();
    auto wrapper = [&reward, &features](uint_t s_next) { return reward(features.row(s_next)); };
    LearnedReward learned(env, wrapper);
    const auto [v_learned, policy_learned] = solve(learned);
    EXPECT_TRUE(v_learned.isApprox(v_true, 1.0e-9));
    EXPECT_EQ(policy_learned, policy_true);

    // a reward that likes water: the solution changes with the weights the wrapper refers to
    DynVec<real_t> likes_water(4);
    likes_water << -0.05, -0.3, 0.5, 1.0;
    reward.set_weights(likes_water);
    const auto [v_water, policy_water] = solve(learned);
    EXPECT_GT(v_water[Grid::state(0, 1)], v_true[Grid::state(0, 1)]);
    EXPECT_EQ(policy_water[Grid::state(0, 1)], Grid::SOUTH); // into the water
}

} // namespace
