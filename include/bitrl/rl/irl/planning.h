#ifndef BITRL_RL_IRL_PLANNING_H
#define BITRL_RL_IRL_PLANNING_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/algorithms/dp/value_iteration.h"
#include "bitrl/rl/irl/expected_visits.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief The best deterministic policy of a tabular environment for the reward `rewards`, the
/// reward of entering each state, by value iteration, as a matrix of the probabilities of the
/// actions, a row a state.
///
/// The environment gives its dynamics with `p(s, a)`, a list of (probability, next state, reward,
/// done); its own rewards are replaced by `rewards`, through a LearnedReward copy of it. Throws
/// std::invalid_argument when `rewards` has not a reward a state.
///
template <typename Env>
DynMat<real_t> optimal_policy(const Env &env, const DynVec<real_t> &rewards, real_t gamma,
                              real_t tolerance = 1.0e-10)
{
    if (static_cast<uint_t>(rewards.size()) != env.n_states())
    {
        throw std::invalid_argument("optimal_policy: expected a reward a state");
    }
    auto reward = [&rewards](uint_t s_next) { return rewards[s_next]; };
    typedef envs::irl::LearnedReward<Env, decltype(reward)> learned_type;
    learned_type learned(env, reward);

    algos::dp::ValueIterationConfig vi;
    vi.gamma = gamma;
    vi.tolerance = tolerance;
    algos::dp::ValueIteration<learned_type> solver(vi);
    solver.actions_before_training_begins(learned);
    for (uint_t sweep = 0; sweep < 100000; ++sweep)
    {
        if (solver.on_training_episode(learned, sweep).stop_training)
        {
            break;
        }
    }
    const auto policy = solver.build_policy(learned);
    std::vector<uint_t> actions(env.n_states());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        actions[s] = policy.on_state(s);
    }
    return deterministic_policy(actions, env.n_actions());
}

///
/// \brief What soft_value_iteration() found
///
struct SoftValueIterationResult
{
    /// The soft values of the states, \f$V(s) = \log \sum_a e^{Q(s, a)}\f$
    DynVec<real_t> values;

    /// The soft values of the actions, a row a state
    DynMat<real_t> q_values;

    /// The policy \f$\pi(a \mid s) = e^{Q(s, a) - V(s)}\f$, a row a state
    DynMat<real_t> policy;

    /// The sweeps over the states it took
    uint_t sweeps{0};

    /// Whether the values changed by at most the tolerance in the last sweep
    bool converged{false};
};

///
/// \brief Soft value iteration: the policy of maximum causal entropy for the reward `rewards`, the
/// reward of entering each state,
/// \f[
/// Q(s, a) = \sum_{s'} P(s' \mid s, a) \left[ R(s') + \gamma V(s') \right],
/// \qquad
/// V(s) = \log \sum_a e^{Q(s, a)},
/// \qquad
/// \pi(a \mid s) = e^{Q(s, a) - V(s)}.
/// \f]
///
/// It is value iteration with the maximum over the actions replaced by its soft version, the log
/// of the sum of the exponentials: the policy takes every action, the better ones more often,
/// and it is the policy that maximum-entropy inverse RL assumes the expert follows. The value of an
/// outcome that ends the episode is not carried on, and a state without outcomes, a terminal
/// state, has value 0 and the uniform policy.
///
/// Every step that does not end the episode earns the entropy of its choice, up to the log of the
/// number of actions, on top of the reward. So with a reward of 0 the policy is not uniform where
/// the episode can end: it steers away from the end, and a reward that is to make it seek the end
/// has to outweigh that bonus.
///
/// The environment gives its dynamics with `p(s, a)`, a list of (probability, next state, reward,
/// done), and its own rewards are not used. It needs `gamma` below 1 to converge, unless every
/// policy ends its episodes. Throws std::invalid_argument when `rewards` has not a reward a state.
///
template <typename Env>
SoftValueIterationResult soft_value_iteration(const Env &env, const DynVec<real_t> &rewards,
                                              real_t gamma, real_t tolerance = 1.0e-10,
                                              uint_t max_sweeps = 100000)
{
    const auto n_states = env.n_states();
    const auto n_actions = env.n_actions();
    if (static_cast<uint_t>(rewards.size()) != n_states)
    {
        throw std::invalid_argument("soft_value_iteration: expected a reward a state");
    }

    // a state is terminal when no action has an outcome
    std::vector<bool> terminal(n_states, true);
    for (uint_t s = 0; s < n_states; ++s)
    {
        for (uint_t a = 0; a < n_actions && terminal[s]; ++a)
        {
            terminal[s] = env.p(s, a).empty();
        }
    }

    SoftValueIterationResult result;
    result.values = DynVec<real_t>::Zero(n_states);
    result.q_values = DynMat<real_t>::Zero(n_states, n_actions);
    DynVec<real_t> values(n_states);
    for (uint_t sweep = 0; sweep < max_sweeps; ++sweep)
    {
        for (uint_t s = 0; s < n_states; ++s)
        {
            if (terminal[s])
            {
                values[s] = 0.0;
                continue;
            }
            for (uint_t a = 0; a < n_actions; ++a)
            {
                real_t q = 0.0;
                for (const auto &outcome : env.p(s, a))
                {
                    const auto next = std::get<1>(outcome);
                    const auto carried = std::get<3>(outcome) ? 0.0 : result.values[next];
                    q += std::get<0>(outcome) * (rewards[next] + gamma * carried);
                }
                result.q_values(s, a) = q;
            }
            // the log of the sum of the exponentials, without overflow
            const real_t top = result.q_values.row(s).maxCoeff();
            values[s] = top + std::log((result.q_values.row(s).array() - top).exp().sum());
        }
        const real_t change = (values - result.values).cwiseAbs().maxCoeff();
        result.values = values;
        result.sweeps = sweep + 1;
        if (change <= tolerance)
        {
            result.converged = true;
            break;
        }
    }

    result.policy.resize(n_states, n_actions);
    for (uint_t s = 0; s < n_states; ++s)
    {
        if (terminal[s])
        {
            result.policy.row(s).setConstant(1.0 / static_cast<real_t>(n_actions));
        }
        else
        {
            result.policy.row(s) = (result.q_values.row(s).array() - result.values[s]).exp();
            result.policy.row(s) /= result.policy.row(s).sum();
        }
    }
    return result;
}

///
/// \brief The expected discounted return of a tabular policy for the reward `rewards`, the reward
/// of entering each state, from the start distribution `start`, computed from the known dynamics
/// with expected_visits()
///
template <typename Env>
real_t policy_value(const Env &env, const DynMat<real_t> &policy, const DynVec<real_t> &rewards,
                    const DynVec<real_t> &start, real_t gamma, uint_t horizon)
{
    if (static_cast<uint_t>(rewards.size()) != env.n_states())
    {
        throw std::invalid_argument("policy_value: expected a reward a state");
    }
    return expected_visits(env, policy, start, gamma, horizon).dot(rewards);
}

///
/// \brief The expected value difference (EVD) of a policy: how much less than the best policy it
/// collects of the true reward `rewards`, the reward of entering each state, from the start
/// distribution `start`. It is 0 for a best policy and positive otherwise.
///
/// It scores a recovered reward by what it is used for: the policy that is best for the recovered
/// reward is scored by the true one. Two rewards that make the same policy best have the same EVD,
/// however different they look.
///
template <typename Env>
real_t expected_value_difference(const Env &env, const DynVec<real_t> &rewards,
                                 const DynMat<real_t> &policy, const DynVec<real_t> &start,
                                 real_t gamma, uint_t horizon)
{
    const auto best = optimal_policy(env, rewards, gamma);
    return policy_value(env, best, rewards, start, gamma, horizon) -
           policy_value(env, policy, rewards, start, gamma, horizon);
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_PLANNING_H
