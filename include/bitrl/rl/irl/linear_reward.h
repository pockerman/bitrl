#ifndef BITRL_RL_IRL_LINEAR_REWARD_H
#define BITRL_RL_IRL_LINEAR_REWARD_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <concepts>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief A reward linear in the features of a state, \f$R_w(s) = w^\top \phi(s)\f$.
///
/// The weights and the features of a state are DynVec<real_t>, row vectors as everywhere in bitrl;
/// a matrix of features has a row a state.
///
/// In bitrl's inverse RL the reward of a step is the reward of the state it enters, so the reward
/// of the step from \f$s\f$ to \f$s'\f$ is \f$R_w(s')\f$.
///
class LinearReward
{
  public:
    LinearReward() = default;

    ///
    /// \brief A reward of `n_features` weights, all 0
    ///
    explicit LinearReward(uint_t n_features) : weights_(DynVec<real_t>::Zero(n_features)) {}

    ///
    /// \brief A reward with the given weights
    ///
    explicit LinearReward(DynVec<real_t> weights) : weights_(std::move(weights)) {}

    uint_t n_features() const noexcept { return weights_.size(); }
    const DynVec<real_t> &weights() const noexcept { return weights_; }

    ///
    /// \brief Replace the weights. Throws std::invalid_argument for a different number of them.
    ///
    void set_weights(DynVec<real_t> weights)
    {
        if (weights.size() != weights_.size())
        {
            throw std::invalid_argument("LinearReward: expected " +
                                        std::to_string(weights_.size()) + " weights");
        }
        weights_ = std::move(weights);
    }

    ///
    /// \brief The reward of a state with features `phi`
    ///
    real_t operator()(const DynVec<real_t> &phi) const
    {
        check_(phi.size());
        return weights_.dot(phi);
    }

    ///
    /// \brief The reward of every state, from a matrix of features with a row a state
    ///
    DynVec<real_t> rewards(const DynMat<real_t> &features) const
    {
        check_(features.cols());
        return (features * weights_.transpose()).transpose();
    }

  private:
    void check_(Eigen::Index n) const
    {
        if (n != weights_.size())
        {
            throw std::invalid_argument("LinearReward: " + std::to_string(n) + " features for " +
                                        std::to_string(weights_.size()) + " weights");
        }
    }

    DynVec<real_t> weights_;
};

///
/// \brief The feature expectations of demonstrations: the discounted sum of the features of the
/// states every episode enters, on average over the episodes,
/// \f[
/// \hat\mu_E = \frac{1}{m} \sum_{i=1}^{m} \sum_{t=0}^{T_i - 1} \gamma^t \phi(s^i_{t+1}).
/// \f]
///
/// The sum starts at the state the first step enters, because the reward of a step is the reward
/// of the state it enters: the expected return of a linear reward is \f$w^\top \hat\mu_E\f$.
/// `phi` gives the features of a state, `phi(state)`, as a DynVec<real_t>. Throws
/// std::invalid_argument for no demonstrations.
///
template <typename StateType, typename ActionType, typename FeatureFn>
requires(!std::same_as<std::remove_cvref_t<FeatureFn>, DynMat<real_t>>) &&
    std::convertible_to<std::invoke_result_t<FeatureFn, const StateType &>, DynVec<real_t>> DynVec<
        real_t> feature_expectations(const Demonstrations<StateType, ActionType> &demonstrations,
                                     FeatureFn &&phi, real_t gamma)
{
    if (demonstrations.empty())
    {
        throw std::invalid_argument("feature_expectations: no demonstrations");
    }
    DynVec<real_t> mu;
    for (const auto &t : demonstrations)
    {
        real_t discount = 1.0;
        for (std::size_t i = 1; i < t.states.size(); ++i)
        {
            const DynVec<real_t> f = phi(t.states[i]);
            if (mu.size() == 0)
            {
                mu = DynVec<real_t>::Zero(f.size());
            }
            mu += discount * f;
            discount *= gamma;
        }
    }
    if (mu.size() == 0)
    {
        throw std::invalid_argument("feature_expectations: the demonstrations take no steps");
    }
    return mu / static_cast<real_t>(demonstrations.size());
}

///
/// \brief The feature expectations of demonstrations in a tabular environment, with the features
/// of state `s` in row `s` of `features`
///
template <std::integral StateType, typename ActionType>
DynVec<real_t> feature_expectations(const Demonstrations<StateType, ActionType> &demonstrations,
                                    const DynMat<real_t> &features, real_t gamma)
{
    return feature_expectations(
        demonstrations,
        [&features](const StateType &s) -> DynVec<real_t>
        {
            if (static_cast<Eigen::Index>(s) >= features.rows())
            {
                throw std::out_of_range("feature_expectations: no features for state " +
                                        std::to_string(s));
            }
            return features.row(static_cast<Eigen::Index>(s));
        },
        gamma);
}

///
/// \brief The discounted visits of demonstrations to every state of a tabular environment: entry
/// `s` is \f$\frac{1}{m} \sum_i \sum_t \gamma^t [s^i_{t+1} = s]\f$, over the states the steps
/// enter, as feature_expectations() counts them. With one-hot features of the states the two are
/// the same. Throws std::invalid_argument for no demonstrations and std::out_of_range for a state
/// not less than `n_states`.
///
template <std::integral StateType, typename ActionType>
DynVec<real_t> state_visits(const Demonstrations<StateType, ActionType> &demonstrations,
                            uint_t n_states, real_t gamma = 1.0)
{
    if (demonstrations.empty())
    {
        throw std::invalid_argument("state_visits: no demonstrations");
    }
    DynVec<real_t> visits = DynVec<real_t>::Zero(n_states);
    for (const auto &t : demonstrations)
    {
        real_t discount = 1.0;
        for (std::size_t i = 1; i < t.states.size(); ++i)
        {
            const auto s = static_cast<uint_t>(t.states[i]);
            if (s >= n_states)
            {
                throw std::out_of_range("state_visits: no state " + std::to_string(s));
            }
            visits[s] += discount;
            discount *= gamma;
        }
    }
    return visits / static_cast<real_t>(demonstrations.size());
}

///
/// \brief Where demonstrations started: entry `s` is the share of the demonstrations whose first
/// state is `s`.
///
/// Maximum-entropy IRL compares the demonstrations' visits with the expected visits of a policy
/// from a distribution of first states. From the environment's own distribution, a draw of
/// demonstrations that happened to start near the goal reaches it more often than any policy can,
/// and no reward matches it; from the demonstrations' own starts, as in Ziebart et al. (2008), the
/// expert's policy matches them exactly when the dynamics are deterministic. Throws
/// std::invalid_argument for no demonstrations or one without states, and std::out_of_range for a
/// state not less than `n_states`.
///
template <std::integral StateType, typename ActionType>
DynVec<real_t> start_distribution(const Demonstrations<StateType, ActionType> &demonstrations,
                                  uint_t n_states)
{
    if (demonstrations.empty())
    {
        throw std::invalid_argument("start_distribution: no demonstrations");
    }
    DynVec<real_t> start = DynVec<real_t>::Zero(n_states);
    for (const auto &t : demonstrations)
    {
        if (t.states.empty())
        {
            throw std::invalid_argument("start_distribution: a demonstration without states");
        }
        const auto s = static_cast<uint_t>(t.states.front());
        if (s >= n_states)
        {
            throw std::out_of_range("start_distribution: no state " + std::to_string(s));
        }
        start[s] += 1.0;
    }
    return start / static_cast<real_t>(demonstrations.size());
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_LINEAR_REWARD_H
