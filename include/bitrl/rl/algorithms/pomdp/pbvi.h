#ifndef BITRL_RL_ALGORITHMS_POMDP_PBVI_H
#define BITRL_RL_ALGORITHMS_POMDP_PBVI_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"
#include "bitrl/rl/policies/alpha_vector_policy.h"

#include <vector>

namespace bitrl
{
namespace rl::algos::pomdp
{

///
/// \brief The settings of pbvi()
///
struct PBVIConfig
{
    ///
    /// \brief The rounds: each backs up the beliefs `n_backups` times, then, but for the last,
    /// adds beliefs
    ///
    uint_t n_expansions{8};

    ///
    /// \brief The backups of every belief in a round
    ///
    uint_t n_backups{40};

    ///
    /// \brief The most beliefs the set may hold
    ///
    uint_t max_beliefs{500};

    ///
    /// \brief The seed of the simulations that find new beliefs
    ///
    uint_t seed{42};
};

///
/// \brief What pbvi() returns
///
struct PBVIResult
{
    ///
    /// \brief At most one alpha vector for each belief
    ///
    policies::AlphaVectorPolicy policy;

    ///
    /// \brief The beliefs it backed up
    ///
    std::vector<std::vector<real_t>> beliefs;

    ///
    /// \brief The value of the initial belief of the model after each round
    ///
    std::vector<real_t> initial_values;
};

///
/// \brief Point-based value iteration, from Pineau, Gordon and Thrun, "Point-based value
/// iteration: an anytime algorithm for POMDPs", IJCAI 2003.
///
/// The value of a POMDP is a function of the belief, too large to find everywhere. PBVI finds
/// it at a set of beliefs the agent can reach, and keeps an alpha vector for each: its value
/// and its slope there. A backup at belief b finds, for each action, the best vector of the
/// beliefs that follow each observation, and keeps the best action's vector. The set grows by
/// simulation: from each belief, an action, a state, a next state and an observation drawn at
/// random give a belief that can follow, and the one farthest from the set joins it.
///
/// The value starts from a lower bound, the least reward for ever, and every backup keeps it
/// one, so `policy.value(b)` is a lower bound on the value of b. The vectors give a policy
/// for every belief, not only those in the set.
///
/// The discount of the model must be less than 1, else std::invalid_argument.
///
PBVIResult pbvi(const envs::pomdp::DiscretePOMDPModel &model, const PBVIConfig &config = {});

} // namespace rl::algos::pomdp
} // namespace bitrl

#endif // BITRL_RL_ALGORITHMS_POMDP_PBVI_H
