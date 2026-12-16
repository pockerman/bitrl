#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/multi_agent/multi_agent_grid_world.h"
#include "bitrl/rl/episode_info.h"
#include "bitrl/rl/multi_agent/multi_agent_trainer.h"
#include "bitrl/rl/trainers/rl_serial_agent_trainer.h"
#include "bitrl/rl/trainers/trainer_types.h"

#include <gtest/gtest.h>

#include <any>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::multi_agent::GridMove;
using bitrl::envs::multi_agent::MultiAgentGridWorld;
using bitrl::rl::EpisodeInfo;
using bitrl::rl::RLSerialAgentTrainer;
using bitrl::rl::TrainerConfig;
using bitrl::rl::multi_agent::MultiAgentEpisodeResult;
using bitrl::rl::multi_agent::MultiAgentTrainer;

struct NoEnv
{
};

// an agent that plays its own episodes and records the hooks it hears, in order
struct RecordingAgent
{
    std::vector<std::string> calls;
    uint_t stop_at{1000};

    void actions_before_training_begins(NoEnv &) { calls.push_back("begin training"); }
    void actions_before_episode_begins(NoEnv &, uint_t e)
    {
        calls.push_back("begin " + std::to_string(e));
    }
    EpisodeInfo on_training_episode(NoEnv &, uint_t e)
    {
        EpisodeInfo info;
        info.episode_index = e;
        info.episode_iterations = e + 1;
        info.episode_reward = 10.0 * static_cast<real_t>(e);
        info.stop_training = e == stop_at;
        return info;
    }
    void actions_after_episode_ends(NoEnv &, uint_t e, const EpisodeInfo &info)
    {
        calls.push_back("end " + std::to_string(e) + " " +
                        std::to_string(static_cast<int>(info.episode_reward)));
    }
    void actions_after_training_ends(NoEnv &) { calls.push_back("end training"); }
};

// an agent with no hooks at all, only its episodes
struct BareAgent
{
    EpisodeInfo on_training_episode(NoEnv &, uint_t e)
    {
        EpisodeInfo info;
        info.episode_reward = static_cast<real_t>(e);
        return info;
    }
};

// a team that always stays where it is, and records the same hooks as RecordingAgent
struct StayingTeam
{
    std::vector<std::string> calls;

    std::vector<uint_t> act(const MultiAgentGridWorld::time_step_type &step) const
    {
        return std::vector<uint_t>(step.n_agents(), static_cast<uint_t>(GridMove::STAY));
    }
    void update(const MultiAgentGridWorld::time_step_type &, const std::vector<uint_t> &,
                const MultiAgentGridWorld::time_step_type &)
    {
    }
    void actions_before_training_begins(MultiAgentGridWorld &)
    {
        calls.push_back("begin training");
    }
    void actions_before_episode_begins(MultiAgentGridWorld &, uint_t e)
    {
        calls.push_back("begin " + std::to_string(e));
    }
    void actions_after_episode_ends(MultiAgentGridWorld &, uint_t e,
                                    const MultiAgentEpisodeResult &result)
    {
        calls.push_back("end " + std::to_string(e) + " " + std::to_string(result.n_steps));
    }
    void actions_after_training_ends(MultiAgentGridWorld &) { calls.push_back("end training"); }
};

MultiAgentGridWorld corridor(uint_t max_steps)
{
    MultiAgentGridWorld env;
    env.make("v1",
             {{"layout", std::any(std::vector<std::string>{"######", "#A..a#", "######"})},
              {"max_steps", std::any(max_steps)}},
             {});
    return env;
}

} // namespace

// the single-agent trainer: the hooks in order, an EpisodeInfo an episode
TEST(TestTrainers, SerialTrainerCallsTheHooksAndRecordsTheEpisodes)
{
    NoEnv env;
    RecordingAgent agent;
    RLSerialAgentTrainer<NoEnv, RecordingAgent> trainer({.n_episodes = 2}, agent);
    const auto result = trainer.train(env);
    ASSERT_EQ(result.n_episodes(), 2u);
    EXPECT_DOUBLE_EQ(result.episodes[1].episode_reward, 10.0);
    EXPECT_EQ(result.episodes[1].episode_iterations, 2u);
    EXPECT_FALSE(result.stopped_early);
    EXPECT_EQ(agent.calls, (std::vector<std::string>{"begin training", "begin 0", "end 0 0",
                                                     "begin 1", "end 1 10", "end training"}));
}

// an episode that says stop_training ends the training, and is the last one recorded
TEST(TestTrainers, SerialTrainerStopsWhenTheAgentSaysSo)
{
    NoEnv env;
    RecordingAgent agent;
    agent.stop_at = 2;
    RLSerialAgentTrainer<NoEnv, RecordingAgent> trainer({.n_episodes = 10}, agent);
    const auto result = trainer.train(env);
    EXPECT_EQ(result.n_episodes(), 3u);
    EXPECT_TRUE(result.stopped_early);
    EXPECT_EQ(agent.calls.back(), "end training");
}

// hooks are optional: an agent with none still trains
TEST(TestTrainers, HooksAreOptional)
{
    NoEnv env;
    BareAgent agent;
    RLSerialAgentTrainer<NoEnv, BareAgent> trainer({.n_episodes = 3}, agent);
    const auto result = trainer.train(env);
    ASSERT_EQ(result.n_episodes(), 3u);
    EXPECT_DOUBLE_EQ(result.episodes[2].episode_reward, 2.0);
}

// the multi-agent trainer: the same settings, the same hooks in the same order, the same result
TEST(TestTrainers, MultiAgentTrainerCallsTheSameHooks)
{
    auto env = corridor(4);
    StayingTeam team;
    MultiAgentTrainer<MultiAgentGridWorld, StayingTeam> trainer({.n_episodes = 2}, team);
    const auto result = trainer.train(env);
    ASSERT_EQ(result.n_episodes(), 2u);
    EXPECT_EQ(result.episodes[0].n_steps, 4u);
    EXPECT_FALSE(result.episodes[0].all_done);
    EXPECT_FALSE(result.stopped_early);
    EXPECT_EQ(team.calls, (std::vector<std::string>{"begin training", "begin 0", "end 0 4",
                                                    "begin 1", "end 1 4", "end training"}));
}

// the positional order of the settings, which the examples that list them rely on
TEST(TestTrainers, ConfigOrder)
{
    const TrainerConfig config{20, 500};
    EXPECT_EQ(config.output_msg_frequency, 20u);
    EXPECT_EQ(config.n_episodes, 500u);
}
