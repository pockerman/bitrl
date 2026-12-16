#ifndef BITRL_RL_TRAINERS_TRAINER_TYPES_H
#define BITRL_RL_TRAINERS_TRAINER_TYPES_H

///
/// \file trainer_types.h
/// \brief What bitrl's trainers share: their settings, what they return, and the hooks they call
/// on what they train. RLSerialAgentTrainer trains one agent that plays its own episodes;
/// multi_agent::MultiAgentTrainer plays the episodes of a multi-agent environment step by step.
///

#include "bitrl/base/bitrl_types.h"
#include "bitsim/bitsim_consts.h"

#include <chrono>
#include <ostream>
#include <vector>

namespace bitrl
{
namespace rl
{

///
/// \brief The settings of a trainer
///
struct TrainerConfig
{
    /// Log an episode every so many episodes; bitsim::consts::INVALID_ID for never
    uint_t output_msg_frequency{bitsim::consts::INVALID_ID};

    /// The episodes to train for, at most
    uint_t n_episodes{0};
};

///
/// \brief What a trainer's train() gives: a record of every episode, of the kind the trainer
/// keeps, EpisodeInfo or multi_agent::MultiAgentEpisodeResult
///
template <typename EpisodeType> struct TrainingResult
{
    typedef EpisodeType episode_type;

    /// An entry per episode played
    std::vector<EpisodeType> episodes;

    /// How long the training took
    std::chrono::duration<real_t> total_time{0.0};

    /// Whether what was trained asked to stop before the last episode
    bool stopped_early{false};

    uint_t n_episodes() const noexcept { return episodes.size(); }
};

template <typename EpisodeType>
std::ostream &operator<<(std::ostream &out, const TrainingResult<EpisodeType> &result)
{
    out << "episodes: " << result.n_episodes() << ", time: " << result.total_time.count() << " s"
        << (result.stopped_early ? ", stopped early" : "");
    return out;
}

namespace detail
{
// the hooks, each called only when what is trained has it
template <typename Agent, typename Env> void before_training(Agent &agent, Env &env)
{
    if constexpr (requires { agent.actions_before_training_begins(env); })
    {
        agent.actions_before_training_begins(env);
    }
}

template <typename Agent, typename Env> void before_episode(Agent &agent, Env &env, uint_t episode)
{
    if constexpr (requires { agent.actions_before_episode_begins(env, episode); })
    {
        agent.actions_before_episode_begins(env, episode);
    }
}

template <typename Agent, typename Env, typename EpisodeType>
void after_episode(Agent &agent, Env &env, uint_t episode, const EpisodeType &result)
{
    if constexpr (requires { agent.actions_after_episode_ends(env, episode, result); })
    {
        agent.actions_after_episode_ends(env, episode, result);
    }
}

template <typename Agent, typename Env> void after_training(Agent &agent, Env &env)
{
    if constexpr (requires { agent.actions_after_training_ends(env); })
    {
        agent.actions_after_training_ends(env);
    }
}
} // namespace detail

} // namespace rl
} // namespace bitrl

#endif // BITRL_RL_TRAINERS_TRAINER_TYPES_H
