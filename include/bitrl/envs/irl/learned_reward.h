#ifndef BITRL_ENVS_IRL_LEARNED_REWARD_H
#define BITRL_ENVS_IRL_LEARNED_REWARD_H

#include "bitrl/base/bitrl_types.h"

#include <any>
#include <concepts>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>

namespace bitrl
{
namespace envs::irl
{

///
/// \brief An environment with its reward replaced by a learned one: what a policy is trained on
/// once inverse RL has recovered a reward.
///
/// The reward is any callable, either of the state the step enters, `reward(s_next)`, of the
/// whole step, `reward(s, a, s_next)`, or of the whole step and whether it ended the episode at a
/// terminal state, `reward(s, a, s_next, terminal)`: a step that ends the episode because it ran
/// out of steps, with `"truncated"` true in the information of its time step, is not terminal.
/// step() returns the time step of the environment with the
/// learned reward in place of the true one, which last_true_reward() still gives. If the
/// environment gives its dynamics with `p(s, a)`, as a tabular one does for value iteration, the
/// wrapper gives them too, with the learned reward in every outcome, so value iteration solves
/// the learned reward.
///
/// The reward must be callable on a const object, as a lambda that is not `mutable` is. It is held
/// by value; to change it while training, hold the reward elsewhere and give
/// the wrapper a callable that refers to it:
///
/// @code{.cpp}
/// LinearReward reward(env.n_features());
/// const auto &features = env.features();
/// LearnedReward learned(env, [&](uint_t s_next) { return reward(features.row(s_next)); });
/// reward.set_weights(w);   // the wrapper now gives the reward of w
/// @endcode
///
template <typename Env, typename RewardFn> class LearnedReward
{
  public:
    typedef Env env_type;
    typedef RewardFn reward_type;
    typedef typename Env::state_type state_type;
    typedef typename Env::action_type action_type;
    typedef typename Env::time_step_type time_step_type;

    static_assert(std::is_invocable_r_v<real_t, const RewardFn &, const state_type &> ||
                      std::is_invocable_r_v<real_t, const RewardFn &, const state_type &,
                                            const action_type &, const state_type &> ||
                      std::is_invocable_r_v<real_t, const RewardFn &, const state_type &,
                                            const action_type &, const state_type &, bool>,
                  "the reward takes the state a step enters; or the state, the action and the "
                  "state the step enters; or those and whether the step ended the episode");

    LearnedReward(Env env, RewardFn reward) : env_(std::move(env)), reward_(std::move(reward)) {}

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options)
    {
        env_.make(version, make_options, reset_options);
    }

    void close() { env_.close(); }
    bool is_created() const { return env_.is_created(); }

    time_step_type reset() { return begin_(env_.reset()); }

    time_step_type reset(uint_t seed) requires requires(Env &e, uint_t s) { e.reset(s); }
    {
        return begin_(env_.reset(seed));
    }

    ///
    /// \brief Step the environment, and give the learned reward of the step
    ///
    time_step_type step(const action_type &action)
    {
        const auto inner = env_.step(action);
        auto s_next = inner.observation();
        const auto r = reward_of_(state_, action, s_next, inner.done() && !truncated_(inner));
        last_true_reward_ = inner.reward();
        state_ = std::move(s_next);
        auto info = inner.info();
        return time_step_type(inner.type(), r, state_, inner.discount(), std::move(info));
    }

    ///
    /// \brief The outcomes of `action` in state `s`, each with the learned reward
    ///
    auto p(const state_type &s, const action_type &action) const requires requires(const Env &e)
    {
        e.p(s, action);
    }
    {
        auto outcomes = env_.p(s, action);
        for (auto &outcome : outcomes)
        {
            std::get<2>(outcome) =
                reward_of_(s, action, std::get<1>(outcome), std::get<3>(outcome));
        }
        return outcomes;
    }

    uint_t n_states() const requires requires(const Env &e) { e.n_states(); }
    {
        return env_.n_states();
    }

    uint_t n_actions() const requires requires(const Env &e) { e.n_actions(); }
    {
        return env_.n_actions();
    }

    ///
    /// \brief The reward of the environment for the last step
    ///
    real_t last_true_reward() const noexcept { return last_true_reward_; }

    RewardFn &reward() noexcept { return reward_; }
    const RewardFn &reward() const noexcept { return reward_; }

    Env &env() noexcept { return env_; }
    const Env &env() const noexcept { return env_; }

  private:
    template <typename InnerTimeStep> time_step_type begin_(const InnerTimeStep &inner)
    {
        state_ = inner.observation();
        last_true_reward_ = 0.0;
        return inner;
    }

    template <typename InnerTimeStep> static bool truncated_(const InnerTimeStep &step)
    {
        const auto &info = step.info();
        const auto itr = info.find("truncated");
        return itr != info.end() && std::any_cast<bool>(itr->second);
    }

    template <typename S, typename A, typename SNext>
    real_t reward_of_(const S &s, const A &a, const SNext &s_next, bool terminal) const
    {
        const state_type next = s_next;
        if constexpr (std::is_invocable_r_v<real_t, const RewardFn &, const state_type &,
                                            const action_type &, const state_type &, bool>)
        {
            return reward_(s, a, next, terminal);
        }
        else if constexpr (std::is_invocable_r_v<real_t, const RewardFn &, const state_type &,
                                                 const action_type &, const state_type &>)
        {
            return reward_(s, a, next);
        }
        else
        {
            return reward_(next);
        }
    }

    Env env_;
    RewardFn reward_;
    state_type state_{};
    real_t last_true_reward_{0.0};
};

} // namespace envs::irl
} // namespace bitrl

#endif // BITRL_ENVS_IRL_LEARNED_REWARD_H
