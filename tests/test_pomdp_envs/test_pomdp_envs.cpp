#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"
#include "bitrl/envs/pomdp/hallway.h"
#include "bitrl/envs/pomdp/observation_history.h"
#include "bitrl/envs/pomdp/one_hot_observation.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/envs/pomdp/t_maze.h"
#include "bitrl/envs/pomdp/tiger.h"

#include <gtest/gtest.h>

#include <any>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::TimeStepTp;
using bitrl::uint_t;
using namespace bitrl::envs::pomdp;

static_assert(partially_observable_env_concept<Tiger>);
static_assert(partially_observable_env_concept<TMaze>);
static_assert(partially_observable_env_concept<Hallway>);
static_assert(partially_observable_env_concept<OneHotObservation<TMaze>>);
static_assert(
    std::is_same_v<ObservationHistory<OneHotObservation<TMaze>>::hidden_state_type, uint_t>);

template <typename Env> Env made(const std::unordered_map<std::string, std::any> &options = {})
{
    Env env;
    env.make("v0", options, {});
    return env;
}

// only the last time step of an episode carries "truncated"
bool truncated(const bitrl::TimeStep<uint_t> &step)
{
    const auto &info = step.info();
    const auto itr = info.find("truncated");
    return itr != info.end() && std::any_cast<bool>(itr->second);
}

// a two-state model: action 0 stays, action 1 moves to state 1, which is terminal
DiscretePOMDPModel two_state_model()
{
    DiscretePOMDPModel model(2, 2, 2, 0.9);
    model.set_initial_belief({1.0, 0.0});
    for (uint_t s = 0; s < 2; ++s)
    {
        model.set_initial_observation(s, s, 1.0);
        for (uint_t a = 0; a < 2; ++a)
        {
            model.set_observation(a, s, s, 1.0);
        }
    }
    model.set_transition(0, 0, 0, 1.0);
    model.set_transition(0, 1, 1, 1.0);
    model.set_reward(0, 1, 1, 5.0);
    model.set_terminal(1);
    return model;
}

} // namespace

TEST(TestDiscretePOMDPModel, ValidatesAndSamples)
{
    auto model = two_state_model();
    EXPECT_NO_THROW(model.validate());
    EXPECT_DOUBLE_EQ(model.expected_reward(0, 1), 5.0);
    EXPECT_DOUBLE_EQ(model.expected_reward(1, 1), 0.0);
    EXPECT_TRUE(model.is_terminal(1));
    EXPECT_EQ(model.sample_initial_state(0.999), 0u);
    EXPECT_EQ(model.sample_next_state(0, 1, 0.0), 1u);
    EXPECT_EQ(model.sample_next_state(1, 0, 0.5), 1u);
    EXPECT_EQ(model.sample_observation(0, 1, 0.3), 1u);

    // u past a sum a little below 1 gives the last likely index
    DiscretePOMDPModel rounded(3, 1, 1, 1.0);
    rounded.set_initial_belief({0.3, 0.7 - 1.0e-12, 0.0});
    EXPECT_EQ(rounded.sample_initial_state(1.0 - 1.0e-13), 1u);
}

TEST(TestDiscretePOMDPModel, Throws)
{
    EXPECT_THROW(DiscretePOMDPModel(0, 1, 1, 0.9), std::invalid_argument);
    EXPECT_THROW(DiscretePOMDPModel(1, 1, 1, 0.0), std::invalid_argument);
    EXPECT_THROW(DiscretePOMDPModel(1, 1, 1, 1.5), std::invalid_argument);

    auto model = two_state_model();
    EXPECT_THROW(model.set_transition(2, 0, 0, 1.0), std::out_of_range);
    EXPECT_THROW(model.set_observation(2, 0, 0, 1.0), std::out_of_range);
    EXPECT_THROW(model.set_initial_observation(0, 2, 1.0), std::out_of_range);
    EXPECT_THROW(model.set_transition(0, 0, 0, 1.5), std::invalid_argument);
    EXPECT_THROW(model.set_initial_belief({1.0}), std::invalid_argument);

    // a transition that does not sum to 1
    auto t = two_state_model();
    t.set_transition(0, 0, 1, 0.5);
    EXPECT_THROW(t.validate(), std::invalid_argument);

    // an observation that does not sum to 1
    auto o = two_state_model();
    o.set_observation(1, 1, 0, 0.5);
    EXPECT_THROW(o.validate(), std::invalid_argument);

    // a terminal state that does not keep the process in it
    auto term = two_state_model();
    term.set_transition(1, 0, 1, 0.0);
    term.set_transition(1, 0, 0, 1.0);
    EXPECT_THROW(term.validate(), std::invalid_argument);

    // a terminal state with a reward
    auto r = two_state_model();
    r.set_reward(1, 0, 1, 1.0);
    EXPECT_THROW(r.validate(), std::invalid_argument);
}

TEST(TestTiger, Model)
{
    const auto env = made<Tiger>();
    const auto &m = env.model();
    EXPECT_EQ(m.n_states(), 2u);
    EXPECT_EQ(env.n_actions(), 3u);
    EXPECT_EQ(env.n_observations(), 3u);
    EXPECT_DOUBLE_EQ(m.discount(), 0.95);
    EXPECT_DOUBLE_EQ(m.observation(Tiger::LISTEN, Tiger::TIGER_LEFT, Tiger::HEAR_LEFT), 0.85);
    EXPECT_DOUBLE_EQ(m.observation(Tiger::LISTEN, Tiger::TIGER_RIGHT, Tiger::HEAR_LEFT), 0.15);
    EXPECT_DOUBLE_EQ(m.expected_reward(Tiger::TIGER_LEFT, Tiger::OPEN_LEFT), -100.0);
    EXPECT_DOUBLE_EQ(m.expected_reward(Tiger::TIGER_LEFT, Tiger::OPEN_RIGHT), 10.0);
    EXPECT_DOUBLE_EQ(m.expected_reward(Tiger::TIGER_RIGHT, Tiger::LISTEN), -1.0);
    EXPECT_DOUBLE_EQ(m.transition(Tiger::TIGER_LEFT, Tiger::OPEN_RIGHT, Tiger::TIGER_RIGHT), 0.5);

    EXPECT_THROW(made<Tiger>({{"listen_accuracy", real_t(0.4)}}), std::invalid_argument);
    EXPECT_THROW(made<Tiger>({{"max_steps", uint_t(0)}}), std::invalid_argument);
}

TEST(TestTiger, ListeningIsRightAsOftenAsTheAccuracy)
{
    auto env = made<Tiger>({{"listen_accuracy", real_t(0.7)}, {"max_steps", uint_t(100000)}});
    const auto first = env.reset(3);
    EXPECT_EQ(first.observation(), Tiger::NOTHING);
    EXPECT_TRUE(first.first());

    const uint_t n = 20000;
    uint_t right = 0;
    for (uint_t i = 0; i < n; ++i)
    {
        const auto step = env.step(Tiger::LISTEN);
        EXPECT_DOUBLE_EQ(step.reward(), Tiger::LISTEN_REWARD);
        right += step.observation() == env.hidden_state() ? 1 : 0;
    }
    EXPECT_NEAR(static_cast<real_t>(right) / n, 0.7, 0.01);
}

TEST(TestTiger, OpeningADoor)
{
    auto env = made<Tiger>();
    env.reset(1);
    const auto tiger = env.hidden_state();
    const auto treasure_door = tiger == Tiger::TIGER_LEFT ? Tiger::OPEN_RIGHT : Tiger::OPEN_LEFT;
    const auto step = env.step(treasure_door);
    EXPECT_DOUBLE_EQ(step.reward(), Tiger::TREASURE_REWARD);
    EXPECT_EQ(step.observation(), Tiger::NOTHING);
    EXPECT_EQ(step.type(), TimeStepTp::MID);

    env.set_hidden_state(Tiger::TIGER_RIGHT);
    EXPECT_DOUBLE_EQ(env.step(Tiger::OPEN_RIGHT).reward(), Tiger::TIGER_REWARD);
    EXPECT_THROW(env.set_hidden_state(2), std::out_of_range);
    EXPECT_THROW(env.step(3), std::invalid_argument);
}

TEST(TestTiger, EpisodesAreCutShortAndRepeatForTheSameSeed)
{
    auto env = made<Tiger>({{"max_steps", uint_t(5)}});
    auto run = [&env](uint_t seed)
    {
        std::vector<uint_t> seen;
        env.reset(seed);
        seen.push_back(env.hidden_state());
        for (uint_t i = 0; i < 5; ++i)
        {
            const auto step = env.step(i % 2 == 0 ? Tiger::LISTEN : Tiger::OPEN_LEFT);
            seen.push_back(step.observation());
            seen.push_back(env.hidden_state());
            EXPECT_EQ(step.last(), i == 4);
            EXPECT_EQ(truncated(step), i == 4);
            // only the last time step has "truncated" in its information
            EXPECT_EQ(step.info().count("truncated"), i == 4 ? 1u : 0u);
        }
        EXPECT_THROW(env.step(Tiger::LISTEN), std::logic_error);
        return seen;
    };
    EXPECT_EQ(run(7), run(7));

    // reset() without a seed moves on to the next seed
    auto a = made<Tiger>();
    auto b = made<Tiger>();
    a.reset();
    b.reset(Tiger::DEFAULT_ENV_SEED);
    EXPECT_EQ(a.hidden_state(), b.hidden_state());
    EXPECT_EQ(a.last_reset_seed(), Tiger::DEFAULT_ENV_SEED);
}

TEST(TestTiger, ACopyGoesOnTheSame)
{
    auto env = made<Tiger>();
    env.reset(11);
    env.step(Tiger::LISTEN);
    auto copy = env;
    for (uint_t i = 0; i < 20; ++i)
    {
        const auto a = env.step(Tiger::LISTEN);
        const auto b = copy.step(Tiger::LISTEN);
        EXPECT_EQ(a.observation(), b.observation());
        EXPECT_EQ(env.hidden_state(), copy.hidden_state());
    }
}

TEST(TestTiger, CallMakeFirst)
{
    Tiger env;
    EXPECT_THROW(env.reset(), std::logic_error);
    EXPECT_THROW(env.step(Tiger::LISTEN), std::logic_error);
}

TEST(TestTMaze, TheSignSaysWhereTheGoalIs)
{
    auto env = made<TMaze>({{"length", uint_t(4)}});
    EXPECT_EQ(env.n_states(), 11u);
    EXPECT_EQ(env.terminal_state(), 10u);
    for (uint_t seed = 0; seed < 20; ++seed)
    {
        const auto first = env.reset(seed);
        const bool north = env.goal_is_north(env.hidden_state());
        EXPECT_EQ(first.observation(), north ? TMaze::CUE_NORTH : TMaze::CUE_SOUTH);
        EXPECT_EQ(env.position(env.hidden_state()), 0u);

        for (uint_t x = 1; x <= 4; ++x)
        {
            const auto step = env.step(TMaze::EAST);
            EXPECT_DOUBLE_EQ(step.reward(), 0.0);
            EXPECT_EQ(step.observation(), x < 4 ? TMaze::CORRIDOR : TMaze::JUNCTION);
            EXPECT_EQ(env.position(env.hidden_state()), x);
        }
        const auto end = env.step(north ? TMaze::NORTH : TMaze::SOUTH);
        EXPECT_DOUBLE_EQ(end.reward(), TMaze::GOAL_REWARD);
        EXPECT_TRUE(end.last());
        EXPECT_FALSE(truncated(end));
        EXPECT_EQ(end.info().count("truncated"), 1u);
        EXPECT_EQ(env.hidden_state(), env.terminal_state());
    }
}

TEST(TestTMaze, WallsAndTheWrongEnd)
{
    auto env = made<TMaze>({{"length", uint_t(1)}});
    env.reset(0);
    env.set_hidden_state(0); // at the sign, the goal north
    EXPECT_DOUBLE_EQ(env.step(TMaze::WEST).reward(), TMaze::WALL_REWARD);
    EXPECT_DOUBLE_EQ(env.step(TMaze::NORTH).reward(), TMaze::WALL_REWARD);
    EXPECT_EQ(env.hidden_state(), 0u);
    EXPECT_EQ(env.step(TMaze::EAST).observation(), TMaze::JUNCTION);
    EXPECT_DOUBLE_EQ(env.step(TMaze::EAST).reward(), TMaze::WALL_REWARD);
    const auto end = env.step(TMaze::SOUTH);
    EXPECT_DOUBLE_EQ(end.reward(), TMaze::WRONG_END_REWARD);
    EXPECT_TRUE(end.last());

    EXPECT_THROW(made<TMaze>({{"length", uint_t(0)}}), std::invalid_argument);
}

TEST(TestTMaze, WithoutMemoryTheAgentIsRightHalfTheTime)
{
    auto env = made<TMaze>({{"length", uint_t(3)}});
    const uint_t n = 2000;
    uint_t goals = 0;
    for (uint_t seed = 0; seed < n; ++seed)
    {
        env.reset(seed);
        for (uint_t x = 0; x < 3; ++x)
        {
            env.step(TMaze::EAST);
        }
        goals += env.step(TMaze::NORTH).reward() > 0.0 ? 1 : 0;
    }
    EXPECT_NEAR(static_cast<real_t>(goals) / n, 0.5, 0.03);
}

TEST(TestHallway, TheDefaultMap)
{
    const auto env = made<Hallway>();
    EXPECT_EQ(env.n_states(), 15u);
    EXPECT_EQ(env.n_observations(), 17u);
    uint_t goals = 0;
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        goals += env.is_goal(s) ? 1 : 0;
    }
    EXPECT_EQ(goals, 1u);
    EXPECT_THROW(env.is_goal(env.n_states()), std::out_of_range);

    // the cell at the top left corner, and the dead end below it
    EXPECT_EQ(env.cell(0), std::make_pair(uint_t(1), uint_t(1)));
    EXPECT_EQ(env.walls(0), Hallway::NORTH_WALL | Hallway::WEST_WALL);
    EXPECT_EQ(env.cell(7), std::make_pair(uint_t(2), uint_t(1)));
    EXPECT_EQ(env.walls(7), Hallway::EAST_WALL | Hallway::WEST_WALL);
    EXPECT_EQ(env.walls(11), Hallway::EAST_WALL | Hallway::SOUTH_WALL | Hallway::WEST_WALL);

    // the agent never starts at the goal, and starts anywhere else with the same probability
    const auto &b = env.model().initial_belief();
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        EXPECT_DOUBLE_EQ(b[s], env.is_goal(s) ? 0.0 : 1.0 / 14.0);
    }
    EXPECT_NEAR(env.model().observation(Hallway::NORTH, 0, env.walls(0)), 0.9 * 0.9 * 0.9 * 0.9,
                1.0e-12);
}

TEST(TestHallway, WithoutNoiseTheAgentSeesTheWallsAndGetsToTheGoal)
{
    const std::vector<std::string> map = {
        "#####", //
        "#..G#", //
        "#####",
    };
    auto env = made<Hallway>(
        {{"map", map}, {"move_probability", real_t(1.0)}, {"sensor_noise", real_t(0.0)}});
    EXPECT_EQ(env.n_states(), 3u);
    for (uint_t seed = 0; seed < 10; ++seed)
    {
        auto step = env.reset(seed);
        EXPECT_FALSE(env.is_goal(env.hidden_state()));
        EXPECT_EQ(step.observation(), env.walls(env.hidden_state()));
        step = env.step(Hallway::NORTH);
        EXPECT_DOUBLE_EQ(step.reward(), 0.0);
        EXPECT_EQ(step.observation(), env.walls(env.hidden_state()));
        while (!step.last())
        {
            step = env.step(Hallway::EAST);
        }
        EXPECT_DOUBLE_EQ(step.reward(), Hallway::GOAL_REWARD);
        EXPECT_EQ(step.observation(), Hallway::AT_GOAL);
        EXPECT_TRUE(env.is_goal(env.hidden_state()));
    }
}

TEST(TestHallway, BadMaps)
{
    using Map = std::vector<std::string>;
    EXPECT_THROW(made<Hallway>({{"map", Map{}}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"map", Map{"#..", "#."}}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"map", Map{"#.x"}}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"map", Map{"#..#"}}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"map", Map{"#GG#"}}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"sensor_noise", real_t(0.6)}}), std::invalid_argument);
    EXPECT_THROW(made<Hallway>({{"move_probability", real_t(0.0)}}), std::invalid_argument);
}

TEST(TestOneHotObservation, OneAtTheObservation)
{
    OneHotObservation<TMaze> env(TMaze{});
    env.make("v0", {{"length", uint_t(2)}}, {});
    EXPECT_EQ(env.n_inputs(), 4u);
    for (uint_t seed = 0; seed < 6; ++seed)
    {
        const auto first = env.reset(seed);
        const auto cue =
            env.env().goal_is_north(env.hidden_state()) ? TMaze::CUE_NORTH : TMaze::CUE_SOUTH;
        std::vector<real_t> expected(4, 0.0);
        expected[cue] = 1.0;
        EXPECT_EQ(first.observation(), expected);
        EXPECT_EQ(env.step(TMaze::EAST).observation(), std::vector<real_t>({0.0, 0.0, 1.0, 0.0}));
    }

    // with the last three observations the sign is still there at the junction
    ObservationHistory<OneHotObservation<TMaze>> history(OneHotObservation<TMaze>(TMaze{}), 3);
    history.make("v0", {{"length", uint_t(2)}}, {});
    history.reset(1);
    history.step(TMaze::EAST);
    const auto seen = history.step(TMaze::EAST).observation();
    ASSERT_EQ(seen.size(), 12u);
    EXPECT_DOUBLE_EQ(seen[0] + seen[1], 1.0); // the sign, oldest first
    EXPECT_DOUBLE_EQ(seen[4 + TMaze::CORRIDOR], 1.0);
    EXPECT_DOUBLE_EQ(seen[8 + TMaze::JUNCTION], 1.0);
}
