#ifndef BITRL_RL_TRAINERS_RL_SERIAL_AGENT_TRAINER_H
#define BITRL_RL_TRAINERS_RL_SERIAL_AGENT_TRAINER_H

#include "bitrl/base/bitrl_log.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/episode_info.h"
#include "bitrl/rl/trainers/trainer_types.h"

#include <chrono>

namespace bitrl
{
namespace rl
{

///
/// \brief Train one agent, an episode at a time.
///
/// The agent plays each episode itself, with on_training_episode(env, episode), which returns an
/// EpisodeInfo: a policy-gradient method collects its rollouts there, dynamic programming makes a
/// sweep. The trainer calls the hooks of the agent that it has,
/// actions_before_training_begins(env), actions_before_episode_begins(env, episode),
/// actions_after_episode_ends(env, episode, info) and actions_after_training_ends(env), the same
/// hooks multi_agent::MultiAgentTrainer calls, and stops when the agent's EpisodeInfo says
/// stop_training.
///
template <typename EnvType, typename AgentType> class RLSerialAgentTrainer
{
  public:
    typedef EnvType env_type;
    typedef AgentType agent_type;
    typedef TrainingResult<EpisodeInfo> result_type;

    RLSerialAgentTrainer(const TrainerConfig &config, agent_type &agent)
        : config_(config), agent_(agent)
    {
    }

    ///
    /// \brief Train for config.n_episodes episodes, or until the agent asks to stop
    ///
    result_type train(env_type &env);

    const TrainerConfig &config() const noexcept { return config_; }

  private:
    TrainerConfig config_;
    agent_type &agent_;
};

template <typename EnvType, typename AgentType>
typename RLSerialAgentTrainer<EnvType, AgentType>::result_type
RLSerialAgentTrainer<EnvType, AgentType>::train(env_type &env)
{
    BITRL_LOG_INFO << "Start training...";
    const auto start = std::chrono::steady_clock::now();

    result_type training;
    training.episodes.reserve(config_.n_episodes);
    detail::before_training(agent_, env);
    for (uint_t episode = 0; episode < config_.n_episodes; ++episode)
    {
        detail::before_episode(agent_, env, episode);
        auto info = agent_.on_training_episode(env, episode);

        if (config_.output_msg_frequency != bitsim::consts::INVALID_ID &&
            config_.output_msg_frequency > 0 && episode % config_.output_msg_frequency == 0)
        {
            BITRL_LOG_INFO << info;
        }
        detail::after_episode(agent_, env, episode, info);
        const bool stop = info.stop_training;
        training.episodes.push_back(std::move(info));
        if (stop)
        {
            BITRL_LOG_INFO << "Stopping training at episode " << episode;
            training.stopped_early = true;
            break;
        }
    }
    detail::after_training(agent_, env);
    training.total_time = std::chrono::steady_clock::now() - start;
    BITRL_LOG_INFO << "Done: " << training;
    return training;
}

} // namespace rl
} // namespace bitrl

#endif // BITRL_RL_TRAINERS_RL_SERIAL_AGENT_TRAINER_H
