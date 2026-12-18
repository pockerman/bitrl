#ifndef BITRL_RL_IRL_DEEP_MAX_ENTROPY_IRL_H
#define BITRL_RL_IRL_DEEP_MAX_ENTROPY_IRL_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"

#include <torch/torch.h>

#include <concepts>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief The settings of DeepMaxEntIRL
///
struct DeepMaxEntIRLConfig
{
    /// The sizes of the hidden layers of the reward network, each followed by a tanh
    std::vector<uint_t> hidden{32, 32};

    /// The discount of the returns and of the visits
    real_t gamma{0.95};

    /// The step of Adam
    real_t learning_rate{1.0e-2};

    /// The L2 penalty of Adam on the weights of the network
    real_t weight_decay{1.0e-4};

    /// The weight of an L2 penalty on the rewards of the states, \f$\frac{\lambda}{2} \sum_s
    /// R_\theta(s)^2\f$, subtracted from the objective; 0 for none. It is a prior on the rewards,
    /// and gives the objective a maximum even when no reward matches the demonstrations
    real_t reward_l2{0.0};

    /// The steps of Adam
    uint_t max_iterations{200};

    /// The steps after which an episode is cut short, as in the environment
    uint_t horizon{1000};

    /// The tolerance of soft value iteration
    real_t soft_tolerance{1.0e-10};

    /// The seed of the initial weights of the network
    uint_t seed{0};

    /// The device the network trains on. The soft value iteration and the visits are computed on
    /// the CPU, so the rewards come back every iteration: a GPU pays only for a large network
    torch::Device device{torch::kCPU};
};

///
/// \brief What DeepMaxEntIRL found
///
struct DeepMaxEntIRLResult
{
    /// The recovered reward of entering every state
    DynVec<real_t> rewards;

    /// The soft policy of the recovered reward, a row a state
    DynMat<real_t> policy;

    /// The expert's discounted visits to every state, from the demonstrations
    DynVec<real_t> expert_visits;

    /// The discounted visits of the soft policy of the recovered reward
    DynVec<real_t> visits;

    /// The norm of the gradient with respect to the rewards, the expert's visits less those of the
    /// soft policy, less `reward_l2` times the rewards, at every step
    std::vector<real_t> gradient_norms;

    /// The objective that the steps ascend at every step,
    /// \f$g(\theta) = \sum_s D_E(s) R_\theta(s) - \mathbb{E}_{s_0}[V_\theta(s_0)]\f$, as in
    /// MaxEntIRL, less the penalty of `reward_l2`
    std::vector<real_t> objectives;

    /// The discounted log-likelihood of the demonstrations under the soft policy at every step, on
    /// average over the episodes
    std::vector<real_t> log_likelihoods;
};

///
/// \brief Deep maximum-entropy inverse RL (Wulfmeier, Ondruska and Posner, 2015): maximum-entropy
/// IRL with a reward that is a neural network of the features of a state, \f$R_\theta(s') =
/// f_\theta(\phi(s'))\f$, for rewards that are not linear in the features.
///
/// The expert is modelled as in MaxEntIRL, by the soft policy of the reward. The gradient of the
/// objective of MaxEntIRL, \f$g = \sum_s D_E(s) R(s) - \mathbb{E}_{s_0}[V(s_0)]\f$, with respect to
/// the reward of each state is the expert's discounted visits to it less those of the soft policy,
/// \f[
/// \frac{\partial g}{\partial R(s)} = D_E(s) - D_\theta(s),
/// \f]
/// and back-propagation carries it through the network. Each step is one soft value iteration,
/// one expected_visits() and one step of Adam. With a linear network, no hidden layers, it is
/// MaxEntIRL with Adam for the optimiser.
///
/// The inputs of the network are standardised with the mean and the standard deviation of the
/// features of the states it is fitted on, which are kept with it, so that rewards() gives the
/// reward of the features of another environment. fit() makes a new network every time, seeded
/// with the seed of the settings.
///
class DeepMaxEntIRL
{
  public:
    ///
    /// \brief A learner of rewards of `n_features` features. Throws std::invalid_argument for no
    /// features, gamma not in (0, 1), settings with no steps, or a negative `reward_l2`.
    ///
    explicit DeepMaxEntIRL(uint_t n_features, DeepMaxEntIRLConfig config = {})
        : n_features_(n_features), config_(std::move(config))
    {
        if (n_features_ == 0)
        {
            throw std::invalid_argument("DeepMaxEntIRL: needs features");
        }
        if (!(config_.gamma > 0.0 && config_.gamma < 1.0))
        {
            throw std::invalid_argument("DeepMaxEntIRL: gamma must be in (0, 1)");
        }
        if (config_.max_iterations == 0 || config_.horizon == 0 || !(config_.learning_rate > 0.0))
        {
            throw std::invalid_argument("DeepMaxEntIRL: max_iterations, horizon and the learning "
                                        "rate must be positive");
        }
        if (!(config_.reward_l2 >= 0.0))
        {
            throw std::invalid_argument("DeepMaxEntIRL: reward_l2 must not be negative");
        }
    }

    ///
    /// \brief Recover the reward of the expert of `demonstrations`. `features` has the features of
    /// state `s` in row `s`, `start` the probability that an episode starts in each state. Throws
    /// std::invalid_argument when the sizes do not agree.
    ///
    template <typename Env, std::integral StateType, std::integral ActionType>
    DeepMaxEntIRLResult fit(const Env &env, const DynMat<real_t> &features,
                            const DynVec<real_t> &start,
                            const Demonstrations<StateType, ActionType> &demonstrations);

    ///
    /// \brief The reward of the network for every row of `features`, a state a row: of the states
    /// it was fitted on, or of another environment with the same features
    ///
    DynVec<real_t> rewards(const DynMat<real_t> &features) const;

    ///
    /// \brief Whether fit() has been called
    ///
    bool is_fitted() const noexcept { return !network_.is_empty(); }

    uint_t n_features() const noexcept { return n_features_; }
    const DeepMaxEntIRLConfig &config() const noexcept { return config_; }

  private:
    torch_tensor_t inputs_(const DynMat<real_t> &features) const;
    torch_tensor_t forward_(const torch_tensor_t &x) const
    {
        return network_->forward((x - mean_) / scale_).squeeze(1);
    }

    uint_t n_features_;
    DeepMaxEntIRLConfig config_;
    mutable torch::nn::Sequential network_{nullptr};
    torch_tensor_t mean_;
    torch_tensor_t scale_;
};

inline torch_tensor_t DeepMaxEntIRL::inputs_(const DynMat<real_t> &features) const
{
    if (static_cast<uint_t>(features.cols()) != n_features_)
    {
        throw std::invalid_argument("DeepMaxEntIRL: " + std::to_string(features.cols()) +
                                    " features, not " + std::to_string(n_features_));
    }
    // Eigen stores by column; a row-major copy has a state a row, as torch reads it
    const Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> rows =
        features.cast<float>();
    // a copy on the device: rows goes away
    return torch::from_blob(const_cast<float *>(rows.data()), {rows.rows(), rows.cols()},
                            torch::kFloat)
        .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
}

inline DynVec<real_t> DeepMaxEntIRL::rewards(const DynMat<real_t> &features) const
{
    if (!is_fitted())
    {
        throw std::logic_error("DeepMaxEntIRL: call fit() first");
    }
    torch::NoGradGuard no_grad;
    const auto r = forward_(inputs_(features)).to(torch::kDouble).cpu().contiguous();
    DynVec<real_t> result(r.size(0));
    for (Eigen::Index s = 0; s < result.size(); ++s)
    {
        result[s] = r.data_ptr<double>()[s];
    }
    return result;
}

template <typename Env, std::integral StateType, std::integral ActionType>
DeepMaxEntIRLResult DeepMaxEntIRL::fit(const Env &env, const DynMat<real_t> &features,
                                       const DynVec<real_t> &start,
                                       const Demonstrations<StateType, ActionType> &demonstrations)
{
    const auto n_states = env.n_states();
    if (static_cast<uint_t>(features.rows()) != n_states)
    {
        throw std::invalid_argument("DeepMaxEntIRL: the features need a row a state");
    }
    const auto x = inputs_(features);

    // standardise the inputs; a feature that does not vary is only centred
    mean_ = x.mean(0);
    scale_ = x.std(0, /*unbiased=*/false);
    scale_ = torch::where(scale_ > 1.0e-6, scale_, torch::ones_like(scale_));

    torch::manual_seed(config_.seed);
    network_ = torch::nn::Sequential();
    auto inputs = static_cast<int64_t>(n_features_);
    for (const auto h : config_.hidden)
    {
        network_->push_back(torch::nn::Linear(inputs, static_cast<int64_t>(h)));
        network_->push_back(torch::nn::Tanh());
        inputs = static_cast<int64_t>(h);
    }
    network_->push_back(torch::nn::Linear(inputs, 1));
    network_->to(config_.device);
    torch::optim::Adam optimiser(
        network_->parameters(),
        torch::optim::AdamOptions(config_.learning_rate).weight_decay(config_.weight_decay));

    DeepMaxEntIRLResult result;
    result.expert_visits = state_visits(demonstrations, n_states, config_.gamma);
    result.rewards.resize(n_states);
    std::vector<float> gradient(n_states);
    for (uint_t i = 0;; ++i)
    {
        const auto r = forward_(x);
        {
            const auto values = r.detach().to(torch::kDouble).cpu().contiguous();
            for (uint_t s = 0; s < n_states; ++s)
            {
                result.rewards[s] = values.data_ptr<double>()[s];
            }
        }
        const auto soft =
            soft_value_iteration(env, result.rewards, config_.gamma, config_.soft_tolerance);
        result.policy = soft.policy;
        result.objectives.push_back(result.rewards.dot(result.expert_visits) -
                                    start.dot(soft.values) -
                                    0.5 * config_.reward_l2 * result.rewards.squaredNorm());
        result.visits = expected_visits(env, result.policy, start, config_.gamma, config_.horizon);
        result.log_likelihoods.push_back(
            log_likelihood(result.policy, demonstrations, config_.gamma));
        const DynVec<real_t> g =
            result.expert_visits - result.visits - config_.reward_l2 * result.rewards;
        result.gradient_norms.push_back(g.norm());
        if (i == config_.max_iterations)
        {
            break;
        }

        // ascend the likelihood: descend minus the gradient of the rewards times the rewards
        for (uint_t s = 0; s < n_states; ++s)
        {
            gradient[s] = static_cast<float>(g[s]);
        }
        const auto upstream =
            torch::from_blob(gradient.data(), {static_cast<int64_t>(n_states)}, torch::kFloat)
                .to(config_.device);
        const auto loss = -(upstream * r).sum();
        optimiser.zero_grad();
        loss.backward();
        optimiser.step();
    }
    network_->eval();
    return result;
}

} // namespace rl::irl
} // namespace bitrl

#endif // USE_PYTORCH

#endif // BITRL_RL_IRL_DEEP_MAX_ENTROPY_IRL_H
