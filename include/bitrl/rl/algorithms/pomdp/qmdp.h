#ifndef BITRL_RL_ALGORITHMS_POMDP_QMDP_H
#define BITRL_RL_ALGORITHMS_POMDP_QMDP_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"
#include "bitrl/rl/policies/alpha_vector_policy.h"

#include <vector>

namespace bitrl
{
namespace rl::algos::pomdp
{

///
/// \brief What qmdp() returns
///
struct QMDPResult
{
    ///
    /// \brief One alpha vector for each action a: Q(., a)
    ///
    policies::AlphaVectorPolicy policy;

    ///
    /// \brief Q(s, a) of the fully observable process, at s * n_actions + a. Its greedy
    /// action, argmax_a Q(s, a), is the best action of an agent that sees the state.
    ///
    std::vector<real_t> q;

    uint_t iterations{0};
    bool converged{false};
};

///
/// \brief QMDP, from Littman, Cassandra and Kaelbling, "Learning policies for partially
/// observable environments: scaling up", ICML 1995.
///
/// Value iteration finds Q(s, a) as if the agent saw the state, and the agent takes the
/// action with the largest sum_s b(s) Q(s, a): it acts as if its uncertainty would vanish after
/// the next step. That makes it fast, and an upper bound on the value of every belief, but it
/// never takes an action only to find out where it is: it does not value information.
///
/// Value iteration stops when no value changes by more than `tolerance`, or after
/// `max_iterations`. With a discount of 1 it converges only if every policy reaches a terminal
/// state.
///
QMDPResult qmdp(const envs::pomdp::DiscretePOMDPModel &model, real_t tolerance = 1.0e-9,
                uint_t max_iterations = 100000);

} // namespace rl::algos::pomdp
} // namespace bitrl

#endif // BITRL_RL_ALGORITHMS_POMDP_QMDP_H
