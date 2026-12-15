#ifndef BITRL_RL_IRL_BEHAVIOUR_CLONING_H
#define BITRL_RL_IRL_BEHAVIOUR_CLONING_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <algorithm>
#include <concepts>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief Behaviour cloning in a tabular environment: the policy that takes, in every state, the
/// actions the expert took there, as often as the expert took them.
///
/// fit() counts how often the expert took each action in each state, \f$N(s, a)\f$, and the policy
/// is
/// \f[
/// \pi(a \mid s) = \frac{N(s, a) + \alpha}{N(s) + \alpha |\mathcal{A}|},
/// \f]
/// with \f$\alpha\f$ the `smoothing`. In a state the expert never visited there is nothing to copy,
/// and the policy is uniform: that is where behaviour cloning goes wrong, and visited() says where
/// it is.
///
class TabularBehaviourCloning
{
  public:
    ///
    /// \brief A policy over `n_states` states and `n_actions` actions, with no demonstrations
    /// yet. Throws std::invalid_argument for no states or actions, or a negative smoothing.
    ///
    TabularBehaviourCloning(uint_t n_states, uint_t n_actions, real_t smoothing = 0.0)
        : n_states_(n_states), n_actions_(n_actions), smoothing_(smoothing),
          counts_(static_cast<std::size_t>(n_states) * n_actions, 0)
    {
        if (n_states == 0 || n_actions == 0)
        {
            throw std::invalid_argument("TabularBehaviourCloning: no states or no actions");
        }
        if (!(smoothing >= 0.0))
        {
            throw std::invalid_argument("TabularBehaviourCloning: the smoothing must be >= 0");
        }
    }

    ///
    /// \brief Forget what was learned and count the actions of `demonstrations`
    ///
    template <std::integral StateType, std::integral ActionType>
    void fit(const Demonstrations<StateType, ActionType> &demonstrations)
    {
        std::fill(counts_.begin(), counts_.end(), 0);
        add(demonstrations);
    }

    ///
    /// \brief Count the actions of more demonstrations, keeping what was counted before, as
    /// DAgger does. Throws std::out_of_range for a state or an action out of range; nothing is
    /// counted then.
    ///
    template <std::integral StateType, std::integral ActionType>
    void add(const Demonstrations<StateType, ActionType> &demonstrations)
    {
        for (const auto &t : demonstrations)
        {
            for (uint_t i = 0; i < t.n_steps(); ++i)
            {
                check_(static_cast<uint_t>(t.states[i]), static_cast<uint_t>(t.actions[i]));
            }
        }
        for (const auto &t : demonstrations)
        {
            for (uint_t i = 0; i < t.n_steps(); ++i)
            {
                ++counts_[index_(static_cast<uint_t>(t.states[i]),
                                 static_cast<uint_t>(t.actions[i]))];
            }
        }
    }

    uint_t n_states() const noexcept { return n_states_; }
    uint_t n_actions() const noexcept { return n_actions_; }
    real_t smoothing() const noexcept { return smoothing_; }

    ///
    /// \brief How often the expert took `a` in `s`
    ///
    uint_t count(uint_t s, uint_t a) const
    {
        check_(s, a);
        return counts_[index_(s, a)];
    }

    ///
    /// \brief How often the expert acted in `s`
    ///
    uint_t visits(uint_t s) const
    {
        check_(s, 0);
        uint_t n = 0;
        for (uint_t a = 0; a < n_actions_; ++a)
        {
            n += counts_[index_(s, a)];
        }
        return n;
    }

    ///
    /// \brief Whether the expert acted in `s`, so that there is something to copy there
    ///
    bool visited(uint_t s) const { return visits(s) > 0; }

    ///
    /// \brief The probability of every action in `s`; uniform in a state the expert never visited
    ///
    DynVec<real_t> probabilities(uint_t s) const
    {
        const auto n = static_cast<real_t>(visits(s));
        DynVec<real_t> p(n_actions_);
        const auto total = n + smoothing_ * n_actions_;
        for (uint_t a = 0; a < n_actions_; ++a)
        {
            p[a] = total > 0.0 ? (counts_[index_(s, a)] + smoothing_) / total
                               : 1.0 / static_cast<real_t>(n_actions_);
        }
        return p;
    }

    ///
    /// \brief The action the expert took most often in `s`, the first of them if several were
    /// taken as often; the first action in a state the expert never visited
    ///
    uint_t action(uint_t s) const
    {
        check_(s, 0);
        uint_t best = 0;
        for (uint_t a = 1; a < n_actions_; ++a)
        {
            if (counts_[index_(s, a)] > counts_[index_(s, best)])
            {
                best = a;
            }
        }
        return best;
    }

    ///
    /// \brief An action drawn from probabilities(s), with `u` uniform in [0, 1)
    ///
    uint_t sample(uint_t s, real_t u) const
    {
        const auto p = probabilities(s);
        real_t cumulative = 0.0;
        for (uint_t a = 0; a + 1 < n_actions_; ++a)
        {
            cumulative += p[a];
            if (u < cumulative)
            {
                return a;
            }
        }
        return n_actions_ - 1;
    }

  private:
    std::size_t index_(uint_t s, uint_t a) const noexcept
    {
        return static_cast<std::size_t>(s) * n_actions_ + a;
    }

    void check_(uint_t s, uint_t a) const
    {
        if (s >= n_states_)
        {
            throw std::out_of_range("TabularBehaviourCloning: no state " + std::to_string(s));
        }
        if (a >= n_actions_)
        {
            throw std::out_of_range("TabularBehaviourCloning: no action " + std::to_string(a));
        }
    }

    uint_t n_states_;
    uint_t n_actions_;
    real_t smoothing_;
    std::vector<uint_t> counts_;
};

///
/// \brief Play `policy` in `env` for `n_episodes` episodes, episode `i` started with
/// `env.reset(first_seed + i)`, and label every state it visits with the action of `expert`
/// there: the data DAgger adds at every round.
///
/// The episodes follow `policy`, so the states are the ones the learner reaches, mistakes and
/// all; the actions recorded are the expert's, `expert(state)`, which are not the ones taken.
/// The rewards are those of the steps taken. A trajectory recorded this way is labelled data for
/// behaviour cloning, not an episode of the expert.
///
template <typename Env, typename Policy, typename Expert>
requires requires(Env &env, uint_t seed) { env.reset(seed); }
auto record_expert_labels(Env &env, Policy &&policy, Expert &&expert, uint_t n_episodes,
                          uint_t first_seed = 0)
    -> Demonstrations<typename Env::state_type, typename Env::action_type>
{
    typedef Demonstrations<typename Env::state_type, typename Env::action_type> result_type;
    result_type labelled;
    for (uint_t i = 0; i < n_episodes; ++i)
    {
        typename result_type::trajectory_type trajectory;
        auto time_step = env.reset(first_seed + i);
        trajectory.states.push_back(time_step.observation());
        while (!time_step.last())
        {
            const auto &state = trajectory.states.back();
            const typename Env::action_type label = expert(state);
            const typename Env::action_type action = policy(state);
            time_step = env.step(action);
            trajectory.actions.push_back(label);
            trajectory.rewards.push_back(time_step.reward());
            trajectory.states.push_back(time_step.observation());
        }
        labelled.add(std::move(trajectory));
    }
    return labelled;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_BEHAVIOUR_CLONING_H
