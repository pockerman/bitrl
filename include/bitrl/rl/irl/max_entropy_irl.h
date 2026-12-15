#ifndef BITRL_RL_IRL_MAX_ENTROPY_IRL_H
#define BITRL_RL_IRL_MAX_ENTROPY_IRL_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/planning.h"

#include <cmath>
#include <concepts>
#include <stdexcept>
#include <string>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief The discounted log-likelihood of `demonstrations` under the tabular policy `policy`, a
/// row a state, on average over the episodes:
/// \f$\frac{1}{m} \sum_i \sum_t \gamma^t \log \pi(a^i_t \mid s^i_t)\f$. Throws
/// std::invalid_argument for no demonstrations.
///
template <std::integral StateType, std::integral ActionType>
real_t log_likelihood(const DynMat<real_t> &policy,
                      const Demonstrations<StateType, ActionType> &demonstrations, real_t gamma)
{
    if (demonstrations.empty())
    {
        throw std::invalid_argument("log_likelihood: no demonstrations");
    }
    real_t total = 0.0;
    for (const auto &t : demonstrations)
    {
        real_t discount = 1.0;
        for (std::size_t i = 0; i < t.actions.size(); ++i)
        {
            total += discount * std::log(policy(static_cast<Eigen::Index>(t.states[i]),
                                                static_cast<Eigen::Index>(t.actions[i])));
            discount *= gamma;
        }
    }
    return total / static_cast<real_t>(demonstrations.size());
}

///
/// \brief The settings of MaxEntIRL
///
struct MaxEntIRLConfig
{
    /// The discount of the returns and of the feature expectations
    real_t gamma{0.95};

    /// The step of gradient ascent on the weights
    real_t learning_rate{0.1};

    /// Stop after this many steps, if the gradient is still larger than the tolerance
    uint_t max_iterations{200};

    /// Stop when the norm of the gradient is at most this
    real_t tolerance{1.0e-4};

    /// The weight of an L2 penalty on the weights, \f$\frac{\lambda}{2} \lVert w \rVert^2\f$;
    /// 0 for none
    real_t l2{0.0};

    /// The steps after which an episode is cut short, as in the environment
    uint_t horizon{1000};

    /// The tolerance of soft value iteration
    real_t soft_tolerance{1.0e-10};
};

///
/// \brief What MaxEntIRL found
///
struct MaxEntIRLResult
{
    /// The weights of the recovered reward, \f$R(s') = w^\top \phi(s')\f$
    DynVec<real_t> weights;

    /// The recovered reward of entering every state
    DynVec<real_t> rewards;

    /// The soft policy of the recovered reward, a row a state
    DynMat<real_t> policy;

    /// The expert's feature expectations, from the demonstrations
    DynVec<real_t> expert_feature_expectations;

    /// The feature expectations of the soft policy of the last weights
    DynVec<real_t> feature_expectations;

    /// The weights before every step, the first the initial ones, and the last ones
    std::vector<DynVec<real_t>> weight_history;

    /// The norm of the gradient at every step
    std::vector<real_t> gradient_norms;

    /// The objective that the steps ascend at every step,
    /// \f$g(w) = w^\top \hat\mu_E - \mathbb{E}_{s_0}[V_w(s_0)] - \frac{\lambda}{2}\lVert w
    /// \rVert^2\f$
    std::vector<real_t> objectives;

    /// The discounted log-likelihood of the demonstrations under the soft policy at every step,
    /// on average over the episodes. Empty when fit() is given feature expectations, not
    /// demonstrations.
    std::vector<real_t> log_likelihoods;

    /// Whether the gradient came down to the tolerance
    bool converged{false};
};

///
/// \brief Maximum-entropy inverse RL (Ziebart et al., 2008), in its causal, discounted form
/// (Ziebart, Bagnell and Dey, 2010): the weights of a reward linear in the features, under which
/// the demonstrations are most likely.
///
/// It models the expert as noisily rational: in state \f$s\f$ the expert takes action \f$a\f$
/// with probability \f$\pi_w(a \mid s) = e^{Q_w(s, a) - V_w(s)}\f$, the soft policy of the reward
/// \f$R_w(s') = w^\top \phi(s')\f$ that soft_value_iteration() computes. Of all the policies whose
/// feature expectations match the expert's, this one commits to nothing more: it has the largest
/// causal entropy. The weights are found by gradient ascent on
/// \f[
/// g(w) = w^\top \hat\mu_E - \mathbb{E}_{s_0}\left[V_w(s_0)\right],
/// \qquad
/// \nabla_w g = \hat\mu_E - \mu(\pi_w),
/// \f]
/// the dual of the problem of maximum entropy: \f$g\f$ is concave, and its gradient is the
/// expert's feature expectations less those of the soft policy, which expected_visits() computes
/// from the known dynamics. At the optimum the two match, as in apprenticeship learning, but here
/// the result is a reward, one that can be taken to another environment with the same features.
///
/// When the dynamics are deterministic and the episodes start as `start` says, \f$g\f$ is the
/// discounted log-likelihood of the demonstrations under \f$\pi_w\f$. With random dynamics it is
/// that likelihood with every next state averaged over the dynamics instead of drawn, and the
/// likelihood of the demonstrations as they were drawn, which log_likelihood() gives, need not
/// rise at every step.
///
/// The environment is tabular with known dynamics, `p(s, a)`. The feature expectations count the
/// states the steps enter, as feature_expectations() of demonstrations does.
///
class MaxEntIRL
{
  public:
    explicit MaxEntIRL(MaxEntIRLConfig config = {}) : config_(config)
    {
        if (!(config_.gamma > 0.0 && config_.gamma < 1.0))
        {
            throw std::invalid_argument("MaxEntIRL: gamma must be in (0, 1)");
        }
        if (!(config_.learning_rate > 0.0) || config_.l2 < 0.0)
        {
            throw std::invalid_argument(
                "MaxEntIRL: the learning rate must be positive, the L2 weight not negative");
        }
        if (config_.max_iterations == 0 || config_.horizon == 0)
        {
            throw std::invalid_argument("MaxEntIRL: max_iterations and horizon must be positive");
        }
    }

    const MaxEntIRLConfig &config() const noexcept { return config_; }

    ///
    /// \brief Recover the reward of the expert of `demonstrations`. `features` has the features of
    /// state `s` in row `s`, `start` the probability that an episode starts in each state, and
    /// `initial` the weights to start from, all 0 when empty. Throws std::invalid_argument when
    /// the sizes do not agree.
    ///
    template <typename Env, std::integral StateType, std::integral ActionType>
    MaxEntIRLResult fit(const Env &env, const DynMat<real_t> &features, const DynVec<real_t> &start,
                        const Demonstrations<StateType, ActionType> &demonstrations,
                        const DynVec<real_t> &initial = {}) const
    {
        return fit_(env, features, start,
                    feature_expectations(demonstrations, features, config_.gamma), initial,
                    &demonstrations);
    }

    ///
    /// \brief Recover a reward from the expert's feature expectations `expert` alone. No
    /// log-likelihoods are recorded.
    ///
    template <typename Env>
    MaxEntIRLResult fit(const Env &env, const DynMat<real_t> &features, const DynVec<real_t> &start,
                        const DynVec<real_t> &expert, const DynVec<real_t> &initial = {}) const
    {
        return fit_(env, features, start, expert, initial,
                    static_cast<const Demonstrations<uint_t, uint_t> *>(nullptr));
    }

    ///
    /// \brief The discounted log-likelihood of `demonstrations` under the tabular policy `policy`,
    /// \f$\frac{1}{m} \sum_i \sum_t \gamma^t \log \pi(a^i_t \mid s^i_t)\f$
    ///
    template <std::integral StateType, std::integral ActionType>
    real_t log_likelihood(const DynMat<real_t> &policy,
                          const Demonstrations<StateType, ActionType> &demonstrations) const
    {
        return irl::log_likelihood(policy, demonstrations, config_.gamma);
    }

  private:
    template <typename Env, typename Demos>
    MaxEntIRLResult fit_(const Env &env, const DynMat<real_t> &features,
                         const DynVec<real_t> &start, const DynVec<real_t> &expert,
                         const DynVec<real_t> &initial, const Demos *demonstrations) const;

    MaxEntIRLConfig config_;
};

template <typename Env, typename Demos>
MaxEntIRLResult MaxEntIRL::fit_(const Env &env, const DynMat<real_t> &features,
                                const DynVec<real_t> &start, const DynVec<real_t> &expert,
                                const DynVec<real_t> &initial, const Demos *demonstrations) const
{
    if (static_cast<uint_t>(features.rows()) != env.n_states() || features.cols() != expert.size())
    {
        throw std::invalid_argument("MaxEntIRL: the features need a row a state and as many "
                                    "columns as the expert's feature expectations");
    }
    if (initial.size() != 0 && initial.size() != features.cols())
    {
        throw std::invalid_argument("MaxEntIRL: expected " + std::to_string(features.cols()) +
                                    " initial weights");
    }

    MaxEntIRLResult result;
    result.expert_feature_expectations = expert;
    DynVec<real_t> w = initial.size() == 0 ? DynVec<real_t>::Zero(features.cols()) : initial;

    for (uint_t i = 0;; ++i)
    {
        result.weight_history.push_back(w);
        result.rewards = (features * w.transpose()).transpose();
        const auto soft =
            soft_value_iteration(env, result.rewards, config_.gamma, config_.soft_tolerance);
        result.policy = soft.policy;
        result.objectives.push_back(w.dot(expert) - start.dot(soft.values) -
                                    0.5 * config_.l2 * w.squaredNorm());
        result.feature_expectations =
            expected_visits(env, result.policy, start, config_.gamma, config_.horizon) * features;
        if (demonstrations != nullptr)
        {
            result.log_likelihoods.push_back(log_likelihood(result.policy, *demonstrations));
        }

        const DynVec<real_t> gradient = expert - result.feature_expectations - config_.l2 * w;
        const real_t norm = gradient.norm();
        result.gradient_norms.push_back(norm);
        if (norm <= config_.tolerance)
        {
            result.converged = true;
            break;
        }
        if (i == config_.max_iterations)
        {
            break;
        }
        w += config_.learning_rate * gradient;
    }
    result.weights = w;
    return result;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_MAX_ENTROPY_IRL_H
