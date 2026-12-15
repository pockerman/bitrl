#ifndef BITRL_RL_IRL_EXPECTED_VISITS_H
#define BITRL_RL_IRL_EXPECTED_VISITS_H

#include "bitrl/base/bitrl_types.h"

#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief A tabular policy that always takes `actions[s]` in state `s`, as a matrix of the
/// probabilities of the actions, a row a state
///
inline DynMat<real_t> deterministic_policy(const std::vector<uint_t> &actions, uint_t n_actions)
{
    DynMat<real_t> policy = DynMat<real_t>::Zero(actions.size(), n_actions);
    for (std::size_t s = 0; s < actions.size(); ++s)
    {
        if (actions[s] >= n_actions)
        {
            throw std::invalid_argument("deterministic_policy: no action " +
                                        std::to_string(actions[s]));
        }
        policy(s, actions[s]) = 1.0;
    }
    return policy;
}

///
/// \brief A tabular policy that takes every action with the same probability
///
inline DynMat<real_t> uniform_policy(uint_t n_states, uint_t n_actions)
{
    return DynMat<real_t>::Constant(n_states, n_actions, 1.0 / static_cast<real_t>(n_actions));
}

///
/// \brief The expected discounted visits of a tabular policy to every state, from the known
/// dynamics: entry `s` is \f$\mathbb{E}\left[\sum_{t=0}^{T-1} \gamma^t [s_{t+1} = s]\right]\f$,
/// over the states the steps enter, as state_visits() counts them in demonstrations.
///
/// `policy` has a row a state and a column an action, the probability of the action in the state.
/// `start` is the distribution of the first state. The episode ends in a state without outcomes,
/// as a terminal state of FeatureGridWorld is, and after `horizon` steps, as an episode is cut
/// short after `max_steps`. The environment gives its dynamics with `p(s, a)`, a list of
/// (probability, next state, reward, done).
///
/// The feature expectations of the policy are then `visits * features`, with the features of
/// state `s` in row `s` of `features`. Throws std::invalid_argument when the sizes do not agree.
///
template <typename Env>
DynVec<real_t> expected_visits(const Env &env, const DynMat<real_t> &policy,
                               const DynVec<real_t> &start, real_t gamma, uint_t horizon)
{
    const auto n_states = env.n_states();
    const auto n_actions = env.n_actions();
    if (static_cast<uint_t>(policy.rows()) != n_states ||
        static_cast<uint_t>(policy.cols()) != n_actions ||
        static_cast<uint_t>(start.size()) != n_states)
    {
        throw std::invalid_argument("expected_visits: the policy needs a row a state and a column "
                                    "an action, and the start a probability a state");
    }

    DynVec<real_t> visits = DynVec<real_t>::Zero(n_states);
    DynVec<real_t> now = start;
    DynVec<real_t> next(n_states);
    real_t discount = 1.0;
    for (uint_t t = 0; t < horizon; ++t)
    {
        next.setZero();
        for (uint_t s = 0; s < n_states; ++s)
        {
            if (now[s] == 0.0)
            {
                continue;
            }
            for (uint_t a = 0; a < n_actions; ++a)
            {
                const auto pa = policy(s, a);
                if (pa == 0.0)
                {
                    continue;
                }
                for (const auto &outcome : env.p(s, a))
                {
                    next[std::get<1>(outcome)] += now[s] * pa * std::get<0>(outcome);
                }
            }
        }
        visits += discount * next;
        // the mass in a state without outcomes stops there: it is not carried on
        now = next;
        discount *= gamma;
        if (now.sum() * discount < 1.0e-14)
        {
            break;
        }
    }
    return visits;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_EXPECTED_VISITS_H
