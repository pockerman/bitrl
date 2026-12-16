#ifndef BITRL_RL_MULTI_AGENT_MULTI_AGENT_TRAINER_H
#define BITRL_RL_MULTI_AGENT_MULTI_AGENT_TRAINER_H

#include "bitrl/base/bitrl_log.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/trainers/trainer_types.h"
#include "bitsim/bitsim_consts.h"

#include <chrono>
#include <concepts>
#include <functional>
#include <vector>

namespace bitrl
{
namespace rl::multi_agent
{

namespace detail
{
// the action env.step() takes: the joint action of every agent, or, for an environment seen by
// one of its agents such as bitrl::envs::multi_agent::DistributedAgentEnv, that agent's action
template <typename EnvType> struct step_action
{
    typedef typename EnvType::action_type type;
};

template <typename EnvType>
requires requires(EnvType env, const typename EnvType::joint_action_type &actions)
{
    env.step(actions);
}
struct step_action<EnvType>
{
    typedef typename EnvType::joint_action_type type;
};
} // namespace detail

///
/// \brief The action a multi-agent environment's step() takes: the joint action of every agent,
/// or the action of one agent when the environment is seen by one of them, as
/// bitrl::envs::multi_agent::DistributedAgentEnv is
///
template <typename EnvType> using step_action_t = typename detail::step_action<EnvType>::type;

///
/// \brief Something that chooses the action a multi-agent environment takes from its time step:
/// one action per agent, a team of controllers or of learners, or, in an environment seen by one
/// agent, that agent's action
///
template <typename ActorType, typename EnvType>
concept multi_agent_actor = requires(ActorType actor, const typename EnvType::time_step_type &step)
{
    {
        actor.act(step)
        } -> std::convertible_to<step_action_t<EnvType>>;
};

///
/// \brief Something that learns: it acts and learns from every transition. A team, such as
/// IndependentQLearning, or one agent of a distributed training, such as QLearningAgent. It may
/// have the hooks of every trainer, actions_before_training_begins(env),
/// actions_before_episode_begins(env, episode), actions_after_episode_ends(env, episode, result)
/// and actions_after_training_ends(env); MultiAgentTrainer calls those it has.
///
template <typename LearnerType, typename EnvType>
concept multi_agent_learner = multi_agent_actor<LearnerType, EnvType> &&
    requires(LearnerType learner, const typename EnvType::time_step_type &step,
             const step_action_t<EnvType> &actions)
{
    learner.update(step, actions, step);
};

///
/// \brief What one episode of a multi-agent environment gave
///
struct MultiAgentEpisodeResult
{
    std::vector<real_t> returns; ///< the undiscounted return of every agent
    uint_t n_steps{0};           ///< the joint steps of the episode
    uint_t n_collisions{0};      ///< the sum of the "collisions" the time steps reported
    bool all_done{false};        ///< whether every agent finished, rather than the step limit

    ///
    /// \brief The sum of the returns of the agents
    ///
    real_t team_return() const noexcept;
};

///
/// \brief Play one episode: reset env, then let actor choose the joint actions until the episode
/// is over.
///
/// \param on_step called with every time step, the first one included, to record the episode
///
template <typename EnvType, typename ActorType>
requires multi_agent_actor<ActorType, EnvType> MultiAgentEpisodeResult
run_episode(EnvType &env, ActorType &actor,
            const std::function<void(const typename EnvType::time_step_type &)> &on_step = {});

///
/// \brief What MultiAgentTrainer::train() gives: an entry per episode
///
typedef TrainingResult<MultiAgentEpisodeResult> MultiAgentTrainingResult;

///
/// \brief Train learners on a multi-agent environment, an episode at a time.
///
/// Every step the learner chooses the action, the environment applies it, and the learner learns
/// from the transition. The learner is a team that chooses the joint action and decides how its
/// agents learn, independently, as IndependentQLearning does, or from the joint experience; or,
/// in an environment seen by one agent such as bitrl::envs::multi_agent::DistributedAgentEnv,
/// which gets the actions of the other agents elsewhere, it is that one agent. Every participant
/// of a distributed training runs one trainer, with the same number of episodes.
///
template <typename EnvType, typename LearnerType>
requires multi_agent_learner<LearnerType, EnvType>
class MultiAgentTrainer
{
  public:
    typedef EnvType env_type;
    typedef LearnerType learner_type;

    typedef MultiAgentTrainingResult result_type;

    MultiAgentTrainer(const TrainerConfig &config, learner_type &learner)
        : config_(config), learner_(learner)
    {
    }

    ///
    /// \brief Run config.n_episodes episodes of training
    ///
    MultiAgentTrainingResult train(env_type &env);

    const TrainerConfig &config() const noexcept { return config_; }

  private:
    TrainerConfig config_;
    learner_type &learner_;
};

inline real_t MultiAgentEpisodeResult::team_return() const noexcept
{
    real_t total = 0.0;
    for (const real_t r : returns)
    {
        total += r;
    }
    return total;
}

namespace detail
{
template <typename TimeStepType>
void accumulate_step(MultiAgentEpisodeResult &result, const TimeStepType &step)
{
    for (uint_t a = 0; a < step.n_agents(); ++a)
    {
        result.returns[a] += step.reward(a);
    }
    if (step.extra().contains("collisions"))
    {
        result.n_collisions += step.template get_extra<uint_t>("collisions");
    }
    ++result.n_steps;
}

template <typename TimeStepType> bool all_done(const TimeStepType &step)
{
    for (uint_t a = 0; a < step.n_agents(); ++a)
    {
        if (!step.done(a))
        {
            return false;
        }
    }
    return true;
}
} // namespace detail

template <typename EnvType, typename ActorType>
requires multi_agent_actor<ActorType, EnvType> MultiAgentEpisodeResult
run_episode(EnvType &env, ActorType &actor,
            const std::function<void(const typename EnvType::time_step_type &)> &on_step)
{
    MultiAgentEpisodeResult result;
    auto step = env.reset();
    result.returns.assign(step.n_agents(), 0.0);
    if (on_step)
    {
        on_step(step);
    }
    while (!step.last())
    {
        step = env.step(actor.act(step));
        detail::accumulate_step(result, step);
        if (on_step)
        {
            on_step(step);
        }
    }
    result.all_done = detail::all_done(step);
    return result;
}

template <typename EnvType, typename LearnerType>
requires multi_agent_learner<LearnerType, EnvType>
    MultiAgentTrainingResult MultiAgentTrainer<EnvType, LearnerType>::train(env_type &env)
{
    const auto start = std::chrono::steady_clock::now();
    MultiAgentTrainingResult training;
    training.episodes.reserve(config_.n_episodes);
    rl::detail::before_training(learner_, env);

    for (uint_t episode = 0; episode < config_.n_episodes; ++episode)
    {
        rl::detail::before_episode(learner_, env, episode);

        MultiAgentEpisodeResult result;
        auto step = env.reset();
        result.returns.assign(step.n_agents(), 0.0);
        while (!step.last())
        {
            const auto actions = learner_.act(step);
            auto next = env.step(actions);
            learner_.update(step, actions, next);
            detail::accumulate_step(result, next);
            step = std::move(next);
        }
        result.all_done = detail::all_done(step);

        rl::detail::after_episode(learner_, env, episode, result);

        if (config_.output_msg_frequency != bitsim::consts::INVALID_ID &&
            config_.output_msg_frequency > 0 && episode % config_.output_msg_frequency == 0)
        {
            BITRL_LOG_INFO << "Episode " << episode << ": team return " << result.team_return()
                           << ", steps " << result.n_steps << ", collisions "
                           << result.n_collisions;
        }
        training.episodes.push_back(std::move(result));
    }

    rl::detail::after_training(learner_, env);
    training.total_time = std::chrono::steady_clock::now() - start;
    return training;
}

} // namespace rl::multi_agent
} // namespace bitrl

#endif // BITRL_RL_MULTI_AGENT_MULTI_AGENT_TRAINER_H
