#ifndef BITRL_RL_ALGORITHMS_POMDP_DISCRETE_BELIEF_H
#define BITRL_RL_ALGORITHMS_POMDP_DISCRETE_BELIEF_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"

#include <vector>

namespace bitrl
{
namespace rl::algos::pomdp
{

///
/// \brief The belief of an agent in a POMDP with finitely many states: the probability of each
/// state given everything the agent did and saw, updated with Bayes' rule from the model.
///
/// After the agent takes `a` and sees `o`,
///
///     b'(s') = P(o | a, s') sum_s P(s' | s, a) b(s) / P(o | b, a)
///
/// The belief holds a pointer to the model, which must outlive it.
///
/// @code
/// DiscreteBelief belief(env.model());
/// auto step = env.reset(seed);
/// belief.start(step.observation());
/// while (!step.done()) {
///     const auto a = policy.action(belief.probabilities());
///     step = env.step(a);
///     belief.update(a, step.observation());
/// }
/// @endcode
///
class DiscreteBelief
{
  public:
    ///
    /// \brief The initial belief of the model, before the agent sees anything
    ///
    explicit DiscreteBelief(const envs::pomdp::DiscretePOMDPModel &model);

    ///
    /// \brief A belief of the agent's choosing; throws std::invalid_argument if it is not a
    /// distribution over the states of the model
    ///
    DiscreteBelief(const envs::pomdp::DiscretePOMDPModel &model, std::vector<real_t> belief);

    ///
    /// \brief Start an episode: the initial belief of the model, given the first observation.
    /// Returns the probability of that observation. Throws std::domain_error if the model
    /// gives it no probability.
    ///
    real_t start(uint_t o);

    ///
    /// \brief The agent took `a` and saw `o`. Returns P(o | b, a), the probability the belief
    /// gave to seeing `o`. Throws std::domain_error, and keeps the belief, if it gave it none.
    ///
    real_t update(uint_t a, uint_t o);

    ///
    /// \brief The belief after taking `a` and seeing `o`, from the belief `b`, and the
    /// probability of seeing `o`, written to `p_o`. The belief is all zeros if `p_o` is 0.
    ///
    static std::vector<real_t> updated(const envs::pomdp::DiscretePOMDPModel &model,
                                       const std::vector<real_t> &b, uint_t a, uint_t o,
                                       real_t &p_o);

    const std::vector<real_t> &probabilities() const noexcept { return b_; }
    real_t operator[](uint_t s) const { return b_.at(s); }

    ///
    /// \brief The state with the largest probability; the first of them if several have it
    ///
    uint_t most_likely() const;

    ///
    /// \brief The entropy of the belief in bits: 0 when the agent is sure, log2 of the number
    /// of states when it gives them all the same probability
    ///
    real_t entropy() const;

  private:
    const envs::pomdp::DiscretePOMDPModel *model_;
    std::vector<real_t> b_;
};

} // namespace rl::algos::pomdp
} // namespace bitrl

#endif // BITRL_RL_ALGORITHMS_POMDP_DISCRETE_BELIEF_H
