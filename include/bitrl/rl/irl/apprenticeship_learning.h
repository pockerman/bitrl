#ifndef BITRL_RL_IRL_APPRENTICESHIP_LEARNING_H
#define BITRL_RL_IRL_APPRENTICESHIP_LEARNING_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/algorithms/dp/value_iteration.h"
#include "bitrl/rl/irl/expected_visits.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief The settings of ApprenticeshipLearning
///
struct ApprenticeshipLearningConfig
{
    /// The discount of the returns and of the feature expectations
    real_t gamma{0.95};

    /// Stop when the margin, the distance from the expert's feature expectations to the nearest
    /// mixture of the policies found, is at most this
    real_t epsilon{1.0e-3};

    /// Stop after this many policies, if the margin is still larger
    uint_t max_iterations{50};

    /// The steps after which an episode is cut short, as in the environment
    uint_t horizon{1000};

    /// The tolerance of value iteration
    real_t tolerance{1.0e-10};
};

///
/// \brief What ApprenticeshipLearning found
///
struct ApprenticeshipResult
{
    /// The policies, a matrix of the probabilities of the actions each, the first the initial one
    std::vector<DynMat<real_t>> policies;

    /// Their feature expectations
    std::vector<DynVec<real_t>> feature_expectations;

    /// The reward weights each policy after the first was the best policy of
    std::vector<DynVec<real_t>> weights;

    /// The margins: `margins[k]` is the distance from the expert's feature expectations to the
    /// mixture of the first k + 1 policies that the projections chose, one a policy
    std::vector<real_t> margins;

    /// The mixture of the policies whose feature expectations are nearest the expert's, a
    /// probability a policy
    std::vector<real_t> mixture;

    /// The feature expectations of that mixture
    DynVec<real_t> mixture_feature_expectations;

    /// Whether the margin came down to epsilon
    bool converged{false};

    ///
    /// \brief The one policy whose feature expectations are nearest the expert's
    ///
    uint_t closest(const DynVec<real_t> &expert) const
    {
        uint_t best = 0;
        real_t distance = std::numeric_limits<real_t>::max();
        for (uint_t i = 0; i < feature_expectations.size(); ++i)
        {
            const auto d = (feature_expectations[i] - expert).norm();
            if (d < distance)
            {
                distance = d;
                best = i;
            }
        }
        return best;
    }
};

///
/// \brief Apprenticeship learning by the projection method (Abbeel and Ng, 2004): a policy that
/// does as well as the expert under every reward linear in the features, found without the
/// reward.
///
/// It does not recover the expert's reward. It looks for policies whose feature expectations come
/// close to the expert's: each iteration takes the reward weights
/// \f$w_i = \hat\mu_E - \bar\mu_{i-1}\f$, the direction in which the policies found so far fall
/// furthest short of the expert, finds the best policy for the reward \f$R(s') = w_i^\top
/// \phi(s')\f$ by value iteration, and projects \f$\hat\mu_E\f$ on the line from
/// \f$\bar\mu_{i-1}\f$ to the new policy's feature expectations \f$\mu_i\f$. \f$\bar\mu_i\f$ is a
/// mixture of the policies found, and the margin \f$\lVert \hat\mu_E - \bar\mu_i \rVert_2\f$ bounds
/// how much worse than the expert the mixture can do under any reward with \f$\lVert w \rVert_2 \le
/// 1\f$.
///
/// The mixture is played by drawing one of its policies at the start of every episode, with the
/// probabilities of `mixture`; its feature expectations are then the mixture of theirs.
///
/// The environment is tabular with known dynamics, `p(s, a)`, and is copied into a LearnedReward
/// for value iteration. The feature expectations count the states the steps enter, as
/// feature_expectations() of demonstrations does.
///
class ApprenticeshipLearning
{
  public:
    explicit ApprenticeshipLearning(ApprenticeshipLearningConfig config = {}) : config_(config)
    {
        if (!(config_.gamma > 0.0 && config_.gamma <= 1.0))
        {
            throw std::invalid_argument("ApprenticeshipLearning: gamma must be in (0, 1]");
        }
        if (config_.max_iterations == 0 || config_.horizon == 0)
        {
            throw std::invalid_argument(
                "ApprenticeshipLearning: max_iterations and horizon must be positive");
        }
    }

    const ApprenticeshipLearningConfig &config() const noexcept { return config_; }

    ///
    /// \brief Find policies that match `expert`, the expert's feature expectations, starting from
    /// `initial`, a matrix of the probabilities of the actions. `features` has the features of
    /// state `s` in row `s`, `start` the probability that an episode starts in each state.
    /// Throws std::invalid_argument when the sizes do not agree.
    ///
    template <typename Env>
    ApprenticeshipResult fit(const Env &env, const DynMat<real_t> &features,
                             const DynVec<real_t> &start, const DynVec<real_t> &expert,
                             const DynMat<real_t> &initial) const;

    ///
    /// \brief The best deterministic policy of `env` for the reward of `weights`, by value
    /// iteration, as a matrix of the probabilities of the actions
    ///
    template <typename Env>
    DynMat<real_t> best_policy(const Env &env, const DynMat<real_t> &features,
                               const DynVec<real_t> &weights) const;

  private:
    ApprenticeshipLearningConfig config_;
};

template <typename Env>
DynMat<real_t> ApprenticeshipLearning::best_policy(const Env &env, const DynMat<real_t> &features,
                                                   const DynVec<real_t> &weights) const
{
    const DynVec<real_t> rewards = (features * weights.transpose()).transpose();
    auto reward = [&rewards](uint_t s_next) { return rewards[s_next]; };
    typedef envs::irl::LearnedReward<Env, decltype(reward)> learned_type;
    learned_type learned(env, reward);

    algos::dp::ValueIterationConfig vi;
    vi.gamma = config_.gamma;
    vi.tolerance = config_.tolerance;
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

template <typename Env>
ApprenticeshipResult ApprenticeshipLearning::fit(const Env &env, const DynMat<real_t> &features,
                                                 const DynVec<real_t> &start,
                                                 const DynVec<real_t> &expert,
                                                 const DynMat<real_t> &initial) const
{
    if (static_cast<uint_t>(features.rows()) != env.n_states() || features.cols() != expert.size())
    {
        throw std::invalid_argument("ApprenticeshipLearning: the features need a row a state and "
                                    "as many columns as the expert's feature expectations");
    }

    const auto mu_of = [&](const DynMat<real_t> &policy) -> DynVec<real_t>
    { return expected_visits(env, policy, start, config_.gamma, config_.horizon) * features; };

    ApprenticeshipResult result;
    result.policies.push_back(initial);
    result.feature_expectations.push_back(mu_of(initial));
    result.mixture = {1.0};
    DynVec<real_t> mu_bar = result.feature_expectations.front();

    for (uint_t i = 0; i < config_.max_iterations; ++i)
    {
        const DynVec<real_t> w = expert - mu_bar;
        const real_t margin = w.norm();
        result.margins.push_back(margin);
        if (margin <= config_.epsilon)
        {
            result.converged = true;
            break;
        }

        const auto policy = best_policy(env, features, w);
        const DynVec<real_t> mu = mu_of(policy);
        result.policies.push_back(policy);
        result.feature_expectations.push_back(mu);
        result.weights.push_back(w);

        // project the expert's feature expectations on the line from mu_bar to mu
        const DynVec<real_t> direction = mu - mu_bar;
        const real_t length2 = direction.squaredNorm();
        real_t alpha = length2 > 0.0 ? direction.dot(expert - mu_bar) / length2 : 0.0;
        alpha = std::clamp(alpha, 0.0, 1.0);
        mu_bar += alpha * direction;
        for (auto &lambda : result.mixture)
        {
            lambda *= 1.0 - alpha;
        }
        result.mixture.push_back(alpha);
    }

    if (!result.converged)
    {
        // the margin after the last policy
        const real_t margin = (expert - mu_bar).norm();
        result.margins.push_back(margin);
        result.converged = margin <= config_.epsilon;
    }
    result.mixture_feature_expectations = mu_bar;
    return result;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_APPRENTICESHIP_LEARNING_H
