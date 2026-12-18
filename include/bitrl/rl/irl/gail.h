#ifndef BITRL_RL_IRL_GAIL_H
#define BITRL_RL_IRL_GAIL_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <torch/torch.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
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
/// \brief The state-action pairs of a policy, as GAILReward records them, and the visits to the
/// absorbing state, which follow every step that ended an episode at a terminal state
///
struct StateActionPairs
{
    std::vector<std::vector<real_t>> states;
    std::vector<uint_t> actions;

    /// Whether each entry is a visit to the absorbing state rather than a pair; the state of such
    /// an entry is empty and its action 0
    std::vector<bool> absorbing;

    uint_t size() const noexcept { return actions.size(); }
    bool empty() const noexcept { return actions.empty(); }
    void clear()
    {
        states.clear();
        actions.clear();
        absorbing.clear();
    }
    void add(const std::vector<real_t> &state, uint_t action)
    {
        states.push_back(state);
        actions.push_back(action);
        absorbing.push_back(false);
    }
    void add_absorbing()
    {
        states.emplace_back();
        actions.push_back(0);
        absorbing.push_back(true);
    }

    /// The visits to the absorbing state
    uint_t n_absorbing() const noexcept
    {
        return static_cast<uint_t>(std::count(absorbing.begin(), absorbing.end(), true));
    }
};

///
/// \brief The settings of GAILDiscriminator
///
struct GAILDiscriminatorConfig
{
    /// The sizes of the hidden layers, each followed by a tanh
    std::vector<uint_t> hidden{64, 64};

    real_t learning_rate{1.0e-3};

    /// The steps of Adam of every update()
    uint_t steps_per_update{10};

    /// The pairs of the expert, and as many of the policy, in a step of Adam
    uint_t batch_size{128};

    /// The seed of the initial weights and of the batches
    uint_t seed{0};

    /// Whether the discriminator also learns the reward of the absorbing state, the state an
    /// episode stays in forever once it ends at a terminal state (Kostrikov et al., 2019)
    bool absorbing{false};

    /// The device the discriminator trains and scores on
    torch::Device device{torch::kCPU};
};

///
/// \brief How well the discriminator told the expert from the policy, before an update
///
struct DiscriminatorStats
{
    /// The mean binary cross-entropy over the steps of the update
    real_t loss{0.0};

    /// The mean probability of the expert's pairs being the expert's, \f$D(s, a)\f$
    real_t expert_probability{0.0};

    /// The mean probability of the policy's pairs being the expert's
    real_t policy_probability{0.0};
};

///
/// \brief The discriminator of generative adversarial imitation learning (Ho and Ermon, 2016),
/// for states that are vectors and a few discrete actions: a network that gives
/// \f$D(s, a)\f$, the probability that the pair \f$(s, a)\f$ is the expert's rather than the
/// policy's.
///
/// It is trained by binary cross-entropy on the expert's pairs, labelled 1, against the policy's,
/// labelled 0. The policy is trained by reinforcement learning on the reward
/// \f[
/// r(s, a) = -\log\left(1 - D(s, a)\right),
/// \f]
/// large where the discriminator takes the policy for the expert: GAIL is the game in which the
/// policy tries to pass for the expert. At its equilibrium the policy's distribution of
/// state-action pairs is the expert's. The reward is always positive, which rewards an episode for
/// going on: in a task whose episodes end by failing, that alone teaches something, whatever the
/// discriminator says.
///
/// The input of the network is the state and a one-hot code of the action; the states are
/// standardised with the mean and the standard deviation of the expert's.
///
/// An episode that ends at a terminal state is worth 0 from then on, which is not neutral: with a
/// reward that is always positive, ending the episode loses reward, and with one that can be
/// negative, such as the logit of \f$D\f$, it can save reward, so the policy learns to end its
/// episodes whatever the expert did. With `absorbing` set, the discriminator follows Kostrikov et
/// al. (2019): after a step that ended an episode at a terminal state the episode enters an
/// absorbing state and stays there, and the network, with one more input that is 1 only there,
/// learns how much that state looks like the expert's. An expert whose demonstrations are only cut
/// short never enters it, so the reward of the absorbing state, and of ending an episode, becomes
/// low. GAILReward adds its discounted value to the reward of the step that ends the episode.
///
class GAILDiscriminator
{
  public:
    typedef std::vector<real_t> state_type;
    typedef uint_t action_type;

    ///
    /// \brief A discriminator of the pairs of `expert`, states of `n_inputs` components and
    /// `n_actions` actions. With `absorbing` set, `ended` tells whether the last step of a
    /// demonstration ended it at a terminal state, rather than cutting it short, and so whether the
    /// expert entered the absorbing state; without it, every demonstration is taken to end at one.
    /// Throws std::invalid_argument for no pairs, a state of the wrong size, an action out of
    /// range, or settings without steps or a batch.
    ///
    GAILDiscriminator(const Demonstrations<state_type, action_type> &expert, uint_t n_inputs,
                      uint_t n_actions, GAILDiscriminatorConfig config = {},
                      std::function<bool(const Trajectory<state_type, action_type> &)> ended = {});

    ///
    /// \brief Train on the expert's pairs against `policy`'s, and return how well it told them
    /// apart. Throws std::invalid_argument for no pairs of the policy.
    ///
    DiscriminatorStats update(const StateActionPairs &policy);

    ///
    /// \brief \f$D(s, a)\f$, the probability that the pair is the expert's
    ///
    real_t probability(const state_type &state, action_type action) const;

    ///
    /// \brief The reward of the policy for the pair, \f$-\log(1 - D(s, a))\f$
    ///
    real_t reward(const state_type &state, action_type action) const;

    ///
    /// \brief The logit of \f$D(s, a)\f$, \f$\log D(s, a) - \log(1 - D(s, a))\f$: a reward that
    /// is positive where the pair looks like the expert's and negative where it does not
    ///
    real_t logit(const state_type &state, action_type action) const;

    ///
    /// \brief The logit of \f$D\f$ in the absorbing state. Throws std::logic_error unless the
    /// settings have `absorbing`.
    ///
    real_t absorbing_logit() const;

    /// The pairs of the expert, without its visits to the absorbing state
    uint_t n_expert_pairs() const noexcept { return n_expert_pairs_; }

    /// The demonstrations that entered the absorbing state
    uint_t n_expert_absorbing() const noexcept { return expert_actions_.size(0) - n_expert_pairs_; }

    const GAILDiscriminatorConfig &config() const noexcept { return config_; }

  private:
    torch_tensor_t inputs_(const std::vector<state_type> &states,
                           const std::vector<action_type> &actions,
                           const std::vector<bool> &absorbing = {}) const;
    uint_t width_() const noexcept { return n_inputs_ + n_actions_ + (config_.absorbing ? 1 : 0); }
    torch_tensor_t logits_(const torch_tensor_t &inputs) const
    {
        return network_->forward(inputs).squeeze(1);
    }
    torch_tensor_t logit_(const state_type &state, action_type action) const;

    uint_t n_inputs_;
    uint_t n_actions_;
    GAILDiscriminatorConfig config_;
    mutable torch::nn::Sequential network_{nullptr};
    std::unique_ptr<torch::optim::Adam> optimiser_;
    torch_tensor_t mean_;
    torch_tensor_t scale_;
    torch_tensor_t expert_inputs_;
    torch_tensor_t expert_actions_;
    uint_t n_expert_pairs_{0};
    std::mt19937_64 rng_;
};

inline GAILDiscriminator::GAILDiscriminator(
    const Demonstrations<state_type, action_type> &expert, uint_t n_inputs, uint_t n_actions,
    GAILDiscriminatorConfig config,
    std::function<bool(const Trajectory<state_type, action_type> &)> ended)
    : n_inputs_(n_inputs), n_actions_(n_actions), config_(std::move(config)), rng_(config_.seed)
{
    if (n_inputs_ == 0 || n_actions_ < 2)
    {
        throw std::invalid_argument("GAILDiscriminator: needs inputs and at least two actions");
    }
    if (config_.steps_per_update == 0 || config_.batch_size == 0)
    {
        throw std::invalid_argument(
            "GAILDiscriminator: steps_per_update and batch_size must be positive");
    }

    std::vector<state_type> states;
    std::vector<action_type> actions;
    for (const auto &t : expert)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            states.push_back(t.states[i]);
            actions.push_back(t.actions[i]);
        }
    }
    if (actions.empty())
    {
        throw std::invalid_argument("GAILDiscriminator: no pairs of the expert");
    }
    n_expert_pairs_ = actions.size();

    // standardise the states with the expert's; the inputs of the actions are left as they are
    const auto on_device = torch::TensorOptions().device(config_.device);
    mean_ = torch::zeros({static_cast<int64_t>(width_())}, on_device);
    scale_ = torch::ones({static_cast<int64_t>(width_())}, on_device);
    const auto raw = inputs_(states, actions);
    const auto n = static_cast<int64_t>(n_inputs_);
    const auto state_part = raw.slice(1, 0, n);
    mean_.slice(0, 0, n).copy_(state_part.mean(0));
    auto spread = state_part.std(0, /*unbiased=*/false);
    spread = torch::where(spread > 1.0e-6, spread, torch::ones_like(spread));
    scale_.slice(0, 0, n).copy_(spread);

    // the expert's visits to the absorbing state, one after every demonstration that ended
    std::vector<bool> absorbing(states.size(), false);
    if (config_.absorbing)
    {
        for (const auto &t : expert)
        {
            if (t.n_steps() > 0 && (!ended || ended(t)))
            {
                states.emplace_back();
                actions.push_back(0);
                absorbing.push_back(true);
            }
        }
    }
    expert_inputs_ = inputs_(states, actions, absorbing);
    expert_actions_ =
        torch::tensor(std::vector<int64_t>(actions.begin(), actions.end())).to(config_.device);

    torch::manual_seed(config_.seed);
    network_ = torch::nn::Sequential();
    auto width = static_cast<int64_t>(width_());
    for (const auto h : config_.hidden)
    {
        network_->push_back(torch::nn::Linear(width, static_cast<int64_t>(h)));
        network_->push_back(torch::nn::Tanh());
        width = static_cast<int64_t>(h);
    }
    network_->push_back(torch::nn::Linear(width, 1));
    network_->to(config_.device);
    optimiser_ = std::make_unique<torch::optim::Adam>(
        network_->parameters(), torch::optim::AdamOptions(config_.learning_rate));
}

inline torch_tensor_t GAILDiscriminator::inputs_(const std::vector<state_type> &states,
                                                 const std::vector<action_type> &actions,
                                                 const std::vector<bool> &absorbing) const
{
    const auto width = width_();
    std::vector<float> values(states.size() * width, 0.0f);
    std::vector<int64_t> absorbing_rows;
    for (std::size_t i = 0; i < states.size(); ++i)
    {
        if (i < absorbing.size() && absorbing[i])
        {
            if (!config_.absorbing)
            {
                throw std::invalid_argument(
                    "GAILDiscriminator: a visit to the absorbing state, without absorbing");
            }
            absorbing_rows.push_back(static_cast<int64_t>(i));
            continue;
        }
        if (states[i].size() != n_inputs_)
        {
            throw std::invalid_argument("GAILDiscriminator: a state of " +
                                        std::to_string(states[i].size()) + " components, not " +
                                        std::to_string(n_inputs_));
        }
        if (actions[i] >= n_actions_)
        {
            throw std::invalid_argument("GAILDiscriminator: no action " +
                                        std::to_string(actions[i]));
        }
        std::copy(states[i].begin(), states[i].end(), values.begin() + i * width);
        values[i * width + n_inputs_ + actions[i]] = 1.0f;
    }
    const auto rows = static_cast<int64_t>(states.size());
    // a copy on the device: values goes away
    const auto x =
        torch::from_blob(values.data(), {rows, static_cast<int64_t>(width)}, torch::kFloat)
            .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
    auto inputs = (x - mean_) / scale_;
    // the absorbing state: no state, no action, and the last input 1
    for (const auto row : absorbing_rows)
    {
        inputs[row].zero_();
        inputs[row][static_cast<int64_t>(width) - 1] = 1.0f;
    }
    return inputs;
}

inline DiscriminatorStats GAILDiscriminator::update(const StateActionPairs &policy)
{
    if (policy.empty())
    {
        throw std::invalid_argument("GAILDiscriminator: no pairs of the policy");
    }
    const auto policy_inputs = inputs_(policy.states, policy.actions, policy.absorbing);
    const auto n_expert = expert_inputs_.size(0);
    const auto n_policy = policy_inputs.size(0);
    const auto batch = static_cast<int64_t>(config_.batch_size);

    DiscriminatorStats stats;
    {
        torch::NoGradGuard no_grad;
        stats.expert_probability = torch::sigmoid(logits_(expert_inputs_)).mean().item<real_t>();
        stats.policy_probability = torch::sigmoid(logits_(policy_inputs)).mean().item<real_t>();
    }

    network_->train();
    std::uniform_int_distribution<int64_t> pick_expert(0, n_expert - 1);
    std::uniform_int_distribution<int64_t> pick_policy(0, n_policy - 1);
    std::vector<int64_t> expert_rows(static_cast<std::size_t>(batch));
    std::vector<int64_t> policy_rows(static_cast<std::size_t>(batch));
    real_t total = 0.0;
    for (uint_t step = 0; step < config_.steps_per_update; ++step)
    {
        for (int64_t i = 0; i < batch; ++i)
        {
            expert_rows[i] = pick_expert(rng_);
            policy_rows[i] = pick_policy(rng_);
        }
        const auto e = expert_inputs_.index_select(
            0, torch::from_blob(expert_rows.data(), {batch}, torch::kLong).to(config_.device));
        const auto p = policy_inputs.index_select(
            0, torch::from_blob(policy_rows.data(), {batch}, torch::kLong).to(config_.device));
        const auto on_device = torch::TensorOptions().device(config_.device);
        const auto loss = torch::nn::functional::binary_cross_entropy_with_logits(
                              logits_(e), torch::ones({batch}, on_device)) +
                          torch::nn::functional::binary_cross_entropy_with_logits(
                              logits_(p), torch::zeros({batch}, on_device));
        optimiser_->zero_grad();
        loss.backward();
        optimiser_->step();
        total += loss.item<real_t>();
    }
    network_->eval();
    stats.loss = total / static_cast<real_t>(config_.steps_per_update);
    return stats;
}

inline torch_tensor_t GAILDiscriminator::logit_(const state_type &state, action_type action) const
{
    return logits_(inputs_({state}, {action}))[0];
}

inline real_t GAILDiscriminator::probability(const state_type &state, action_type action) const
{
    torch::NoGradGuard no_grad;
    return torch::sigmoid(logit_(state, action)).item<real_t>();
}

inline real_t GAILDiscriminator::logit(const state_type &state, action_type action) const
{
    torch::NoGradGuard no_grad;
    return logit_(state, action).item<real_t>();
}

inline real_t GAILDiscriminator::absorbing_logit() const
{
    if (!config_.absorbing)
    {
        throw std::logic_error("GAILDiscriminator: no absorbing state without absorbing");
    }
    torch::NoGradGuard no_grad;
    return logits_(inputs_({state_type{}}, {0}, {true}))[0].item<real_t>();
}

inline real_t GAILDiscriminator::reward(const state_type &state, action_type action) const
{
    // -log(1 - sigmoid(x)) = softplus(x), without the loss of precision near D = 1
    torch::NoGradGuard no_grad;
    return torch::nn::functional::softplus(logit_(state, action)).item<real_t>();
}

///
/// \brief The reward GAILReward gives the policy
///
enum class GAILRewardForm
{
    /// \f$-\log(1 - D(s, a))\f$, always positive, as in GAIL: it also pays for going on
    SURVIVAL,

    /// \f$\log D(s, a) - \log(1 - D(s, a))\f$, positive where the pair looks like the expert's
    /// and negative where it does not, as in AIRL: no bonus for going on
    LOGIT
};

///
/// \brief The reward of GAIL for an environment wrapped in LearnedReward: the reward of the
/// discriminator for the state and the action of every step, which it also records, so that the
/// pairs the policy visited while it trained can train the discriminator next.
///
/// If the discriminator learns the absorbing state, a step that ends the episode at a terminal
/// state is also followed by a visit to it, which the reward records too, and its reward includes
/// the rest of the episode, spent in the absorbing state:
/// \f$\gamma\, r_{abs} / (1 - \gamma)\f$, with \f$\gamma\f$ the discount of the policy.
///
/// Copies share the discriminator and the record, so the wrapper can hold a copy:
///
/// @code{.cpp}
/// GAILReward reward(discriminator);
/// LearnedReward env(CartPole(...), reward);
/// // train the policy on env for a few episodes, then
/// discriminator.update(reward.pairs());
/// reward.clear();
/// @endcode
///
class GAILReward
{
  public:
    ///
    /// \brief The reward of `discriminator` in the given form; `gamma` is the discount of the
    /// policy, used only for the absorbing state. Throws std::invalid_argument for a `gamma`
    /// outside [0, 1).
    ///
    explicit GAILReward(const GAILDiscriminator &discriminator,
                        GAILRewardForm form = GAILRewardForm::SURVIVAL, real_t gamma = 0.99)
        : discriminator_(&discriminator), form_(form), gamma_(gamma),
          pairs_(std::make_shared<StateActionPairs>())
    {
        if (!(gamma_ >= 0.0 && gamma_ < 1.0))
        {
            throw std::invalid_argument("GAILReward: gamma must be in [0, 1)");
        }
    }

    real_t operator()(const std::vector<real_t> &state, uint_t action,
                      const std::vector<real_t> &next) const
    {
        return (*this)(state, action, next, false);
    }

    real_t operator()(const std::vector<real_t> &state, uint_t action,
                      const std::vector<real_t> & /*next*/, bool terminal) const
    {
        pairs_->add(state, action);
        auto r = form_ == GAILRewardForm::SURVIVAL ? discriminator_->reward(state, action)
                                                   : discriminator_->logit(state, action);
        if (terminal && discriminator_->config().absorbing)
        {
            pairs_->add_absorbing();
            r += gamma_ / (1.0 - gamma_) * absorbing_reward();
        }
        return r;
    }

    ///
    /// \brief The reward of a step in the absorbing state, in the form of this reward. Throws
    /// std::logic_error unless the discriminator learns the absorbing state.
    ///
    real_t absorbing_reward() const
    {
        const auto x = discriminator_->absorbing_logit();
        // softplus, as GAILDiscriminator::reward
        return form_ == GAILRewardForm::SURVIVAL
                   ? (x > 0.0 ? x + std::log1p(std::exp(-x)) : std::log1p(std::exp(x)))
                   : x;
    }

    GAILRewardForm form() const noexcept { return form_; }
    real_t gamma() const noexcept { return gamma_; }

    ///
    /// \brief The pairs rewarded since the last clear()
    ///
    const StateActionPairs &pairs() const noexcept { return *pairs_; }
    void clear() { pairs_->clear(); }

  private:
    const GAILDiscriminator *discriminator_;
    GAILRewardForm form_;
    real_t gamma_;
    std::shared_ptr<StateActionPairs> pairs_;
};

} // namespace rl::irl
} // namespace bitrl

#endif // USE_PYTORCH

#endif // BITRL_RL_IRL_GAIL_H
