#ifndef BITRL_RL_IRL_NEURAL_BEHAVIOUR_CLONING_H
#define BITRL_RL_IRL_NEURAL_BEHAVIOUR_CLONING_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <torch/torch.h>

#include <algorithm>
#include <cmath>
#include <numeric>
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
/// \brief The settings of BehaviourCloning
///
struct BehaviourCloningConfig
{
    /// The sizes of the hidden layers, each followed by a tanh
    std::vector<uint_t> hidden{64, 64};

    /// Passes over the data
    uint_t epochs{50};

    /// The state-action pairs of a step of Adam
    uint_t batch_size{64};

    real_t learning_rate{1.0e-3};
    real_t weight_decay{0.0};

    /// The seed of the initial weights and of the order of the data
    uint_t seed{0};

    /// The device the network trains and predicts on
    torch::Device device{torch::kCPU};
};

///
/// \brief Behaviour cloning with a neural network, for states that are vectors and a few discrete
/// actions: a classifier from the state to the expert's action, trained by cross-entropy.
///
/// fit() makes a new network every time, so the same data and seed give the same network. The
/// inputs are standardised with the mean and the standard deviation of the states in the data,
/// which are kept with the network.
///
/// libtorch draws the initial weights from one generator for the whole process; fit() seeds it
/// with the seed of the settings.
///
class BehaviourCloning
{
  public:
    typedef std::vector<real_t> state_type;
    typedef uint_t action_type;

    ///
    /// \brief A cloner of states of `n_inputs` components and `n_actions` actions. Throws
    /// std::invalid_argument for no inputs, fewer than two actions, or settings with no epochs or
    /// an empty batch.
    ///
    BehaviourCloning(uint_t n_inputs, uint_t n_actions, BehaviourCloningConfig config = {})
        : n_inputs_(n_inputs), n_actions_(n_actions), config_(std::move(config))
    {
        if (n_inputs == 0 || n_actions < 2)
        {
            throw std::invalid_argument("BehaviourCloning: needs inputs and at least two actions");
        }
        if (config_.epochs == 0 || config_.batch_size == 0)
        {
            throw std::invalid_argument("BehaviourCloning: epochs and batch_size must be positive");
        }
    }

    ///
    /// \brief Train a new network on the state-action pairs of `demonstrations`, and return the
    /// mean cross-entropy of the last epoch. Throws std::invalid_argument for no pairs, a state
    /// of the wrong size or an action out of range.
    ///
    real_t fit(const Demonstrations<state_type, action_type> &demonstrations);

    ///
    /// \brief Whether fit() has been called
    ///
    bool is_fitted() const noexcept { return !network_.is_empty(); }

    ///
    /// \brief The probability of every action in `state`
    ///
    std::vector<real_t> probabilities(const state_type &state) const;

    ///
    /// \brief The most likely action in `state`
    ///
    action_type action(const state_type &state) const;

    ///
    /// \brief The share of the state-action pairs of `demonstrations` whose action is the most
    /// likely one
    ///
    real_t accuracy(const Demonstrations<state_type, action_type> &demonstrations) const;

    ///
    /// \brief The mean cross-entropy of every epoch of the last fit()
    ///
    const std::vector<real_t> &losses() const noexcept { return losses_; }

    uint_t n_inputs() const noexcept { return n_inputs_; }
    uint_t n_actions() const noexcept { return n_actions_; }
    const BehaviourCloningConfig &config() const noexcept { return config_; }

  private:
    /// The states and actions of the data, as tensors
    std::pair<torch_tensor_t, torch_tensor_t>
    tensors_(const Demonstrations<state_type, action_type> &demonstrations) const;

    torch_tensor_t logits_(const torch_tensor_t &states) const;

    void check_fitted_() const
    {
        if (!is_fitted())
        {
            throw std::logic_error("BehaviourCloning: call fit() first");
        }
    }

    uint_t n_inputs_;
    uint_t n_actions_;
    BehaviourCloningConfig config_;
    mutable torch::nn::Sequential network_{nullptr};
    torch_tensor_t mean_;
    torch_tensor_t scale_;
    std::vector<real_t> losses_;
};

inline std::pair<torch_tensor_t, torch_tensor_t>
BehaviourCloning::tensors_(const Demonstrations<state_type, action_type> &demonstrations) const
{
    std::vector<float> states;
    std::vector<int64_t> actions;
    for (const auto &t : demonstrations)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            const auto &s = t.states[i];
            if (s.size() != n_inputs_)
            {
                throw std::invalid_argument("BehaviourCloning: a state of " +
                                            std::to_string(s.size()) + " components, not " +
                                            std::to_string(n_inputs_));
            }
            if (t.actions[i] >= n_actions_)
            {
                throw std::invalid_argument("BehaviourCloning: no action " +
                                            std::to_string(t.actions[i]));
            }
            states.insert(states.end(), s.begin(), s.end());
            actions.push_back(static_cast<int64_t>(t.actions[i]));
        }
    }
    const auto n = static_cast<int64_t>(actions.size());
    // copies on the device: the vectors go away
    auto x = torch::from_blob(states.data(), {n, static_cast<int64_t>(n_inputs_)}, torch::kFloat)
                 .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
    auto y = torch::from_blob(actions.data(), {n}, torch::kLong)
                 .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
    return {x, y};
}

inline torch_tensor_t BehaviourCloning::logits_(const torch_tensor_t &states) const
{
    return network_->forward((states - mean_) / scale_);
}

inline real_t BehaviourCloning::fit(const Demonstrations<state_type, action_type> &demonstrations)
{
    auto [x, y] = tensors_(demonstrations);
    const auto n = x.size(0);
    if (n == 0)
    {
        throw std::invalid_argument("BehaviourCloning: no state-action pairs to learn from");
    }

    // standardise the inputs; a component that does not vary is only centred
    mean_ = x.mean(0);
    scale_ = n > 1 ? x.std(0, /*unbiased=*/false) : torch::ones({x.size(1)}, x.options());
    scale_ = torch::where(scale_ > 1.0e-6, scale_, torch::ones_like(scale_));

    torch::manual_seed(config_.seed);
    network_ = torch::nn::Sequential();
    auto inputs = static_cast<int64_t>(n_inputs_);
    for (const auto h : config_.hidden)
    {
        network_->push_back(torch::nn::Linear(inputs, static_cast<int64_t>(h)));
        network_->push_back(torch::nn::Tanh());
        inputs = static_cast<int64_t>(h);
    }
    network_->push_back(torch::nn::Linear(inputs, static_cast<int64_t>(n_actions_)));
    network_->to(config_.device);

    torch::optim::Adam optimiser(
        network_->parameters(),
        torch::optim::AdamOptions(config_.learning_rate).weight_decay(config_.weight_decay));
    std::mt19937_64 rng(config_.seed);
    std::vector<int64_t> order(static_cast<std::size_t>(n));
    std::iota(order.begin(), order.end(), 0);
    const auto batch = static_cast<int64_t>(config_.batch_size);

    losses_.clear();
    network_->train();
    for (uint_t epoch = 0; epoch < config_.epochs; ++epoch)
    {
        std::shuffle(order.begin(), order.end(), rng);
        const auto index = torch::from_blob(order.data(), {n}, torch::kLong).to(config_.device);
        real_t total = 0.0;
        for (int64_t start = 0; start < n; start += batch)
        {
            const auto rows = index.slice(0, start, std::min(start + batch, n));
            const auto loss = torch::nn::functional::cross_entropy(logits_(x.index_select(0, rows)),
                                                                   y.index_select(0, rows));
            optimiser.zero_grad();
            loss.backward();
            optimiser.step();
            total += loss.item<real_t>() * static_cast<real_t>(rows.size(0));
        }
        losses_.push_back(total / static_cast<real_t>(n));
    }
    network_->eval();
    return losses_.back();
}

inline std::vector<real_t> BehaviourCloning::probabilities(const state_type &state) const
{
    check_fitted_();
    if (state.size() != n_inputs_)
    {
        throw std::invalid_argument("BehaviourCloning: a state of " + std::to_string(state.size()) +
                                    " components, not " + std::to_string(n_inputs_));
    }
    torch::NoGradGuard no_grad;
    std::vector<float> s(state.begin(), state.end());
    const auto x = torch::from_blob(s.data(), {1, static_cast<int64_t>(n_inputs_)}, torch::kFloat)
                       .to(config_.device);
    // the probabilities come back to the CPU at once
    const auto p = torch::softmax(logits_(x), 1).squeeze(0).to(torch::kDouble).cpu();
    std::vector<real_t> result(n_actions_);
    for (uint_t a = 0; a < n_actions_; ++a)
    {
        result[a] = p[static_cast<int64_t>(a)].item<real_t>();
    }
    return result;
}

inline BehaviourCloning::action_type BehaviourCloning::action(const state_type &state) const
{
    const auto p = probabilities(state);
    return static_cast<action_type>(std::distance(p.begin(), std::max_element(p.begin(), p.end())));
}

inline real_t
BehaviourCloning::accuracy(const Demonstrations<state_type, action_type> &demonstrations) const
{
    check_fitted_();
    auto [x, y] = tensors_(demonstrations);
    if (x.size(0) == 0)
    {
        throw std::invalid_argument("BehaviourCloning: no state-action pairs to score");
    }
    torch::NoGradGuard no_grad;
    const auto predicted = logits_(x).argmax(1);
    return predicted.eq(y).to(torch::kDouble).mean().item<real_t>();
}

} // namespace rl::irl
} // namespace bitrl

#endif // USE_PYTORCH

#endif // BITRL_RL_IRL_NEURAL_BEHAVIOUR_CLONING_H
