#ifndef BITRL_RL_IRL_AIRL_H
#define BITRL_RL_IRL_AIRL_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <torch/torch.h>

#include <functional>
#include <memory>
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
/// \brief Steps of a policy, as AIRLReward records them: the state, the action, the state the
/// step entered, and whether the step ended the episode at a terminal state
///
struct Transitions
{
    std::vector<std::vector<real_t>> states;
    std::vector<uint_t> actions;
    std::vector<std::vector<real_t>> next_states;
    std::vector<bool> terminals;

    uint_t size() const noexcept { return actions.size(); }
    bool empty() const noexcept { return actions.empty(); }
    void clear()
    {
        states.clear();
        actions.clear();
        next_states.clear();
        terminals.clear();
    }
    void add(const std::vector<real_t> &s, uint_t a, const std::vector<real_t> &s_next,
             bool terminal)
    {
        states.push_back(s);
        actions.push_back(a);
        next_states.push_back(s_next);
        terminals.push_back(terminal);
    }
};

///
/// \brief The log-probabilities of a policy: for states [N, n_inputs] and actions [N], of kind
/// long, the log-probability of each action in its state, [N]. The states and actions are on the
/// discriminator's device, AIRLDiscriminatorConfig::device; the result may be on any device
///
typedef std::function<torch_tensor_t(const torch_tensor_t &, const torch_tensor_t &)> LogProbFn;

///
/// \brief The settings of AIRLDiscriminator
///
struct AIRLDiscriminatorConfig
{
    /// The sizes of the hidden layers of the reward g and of the shaping h, each followed by a
    /// tanh
    std::vector<uint_t> hidden{64, 64};

    /// The discount of the shaping term, the discount of the policy's training
    real_t gamma{0.99};

    real_t learning_rate{1.0e-3};

    /// The steps of Adam of every update()
    uint_t steps_per_update{10};

    /// The steps of the expert, and as many of the policy, in a step of Adam
    uint_t batch_size{128};

    /// The components of the state that the reward g reads; all of them when empty
    std::vector<uint_t> inputs;

    /// The components of the state that the shaping h reads; all of them when empty. h becomes the
    /// value of the expert's policy, which may depend on more of the state than the reward does:
    /// the heading of a robot, say, when the reward depends only on where it is
    std::vector<uint_t> shaping_inputs;

    /// The seed of the initial weights and of the batches
    uint_t seed{0};

    /// The device the discriminator trains and scores on. The log-probabilities of the policy
    /// are asked for with tensors on this device
    torch::Device device{torch::kCPU};
};

///
/// \brief How well the discriminator told the expert from the policy, before an update
///
struct AIRLStats
{
    /// The mean binary cross-entropy over the steps of the update
    real_t loss{0.0};

    /// The mean probability of the expert's steps being the expert's
    real_t expert_probability{0.0};

    /// The mean probability of the policy's steps being the expert's
    real_t policy_probability{0.0};
};

///
/// \brief The discriminator of adversarial inverse reinforcement learning (Fu, Luo and Levine,
/// 2018), which recovers a reward of the state that can be taken to train another policy.
///
/// Like GAIL's, it tells the expert's steps from the policy's, but its form is fixed:
/// \f[
/// D(s, a, s') = \frac{e^{f(s, a, s')}}{e^{f(s, a, s')} + \pi(a \mid s)},
/// \qquad
/// f(s, a, s') = g(s') + \gamma h(s') - h(s),
/// \f]
/// with \f$\pi\f$ the policy being trained, and \f$g\f$ and \f$h\f$ two networks of the state.
/// The logit of \f$D\f$ is \f$f - \log \pi(a \mid s)\f$, and that is the policy's reward: the
/// reward \f$f\f$ and the entropy of the policy. At the optimum \f$f\f$ is the advantage of the
/// expert's soft policy; \f$h\f$ takes up the shaping, a potential, and \f$g\f$ is left with a
/// reward of the state, disentangled from the dynamics. \f$g\f$ is what reward() gives.
///
/// In bitrl's inverse RL the reward of a step is that of the state it enters, so \f$g\f$ reads
/// \f$s'\f$. On a step that ends the episode at a terminal state, \f$h(s')\f$ is not counted:
/// nothing follows it.
///
/// \f$g\f$ reads the components of the state in `config.inputs` and \f$h\f$ those in
/// `config.shaping_inputs`, standardised with the mean and the standard deviation of the expert's
/// states. At the optimum \f$h\f$ is the expert's value, so it needs every component the value
/// depends on, even those the reward does not.
///
class AIRLDiscriminator
{
  public:
    typedef std::vector<real_t> state_type;
    typedef uint_t action_type;
    typedef Demonstrations<state_type, action_type> demonstrations_type;
    typedef typename demonstrations_type::trajectory_type trajectory_type;

    ///
    /// \brief A discriminator of the steps of `expert`, states of `n_inputs` components and
    /// `n_actions` actions. `ended` tells whether the last step of a demonstration ended it at a
    /// terminal state, rather than cutting it short; without it, every demonstration is taken to
    /// end at one. Throws std::invalid_argument for no steps, a state of the wrong size, an action
    /// out of range, inputs beyond the state, or settings without steps or a batch.
    ///
    AIRLDiscriminator(const demonstrations_type &expert, uint_t n_inputs, uint_t n_actions,
                      AIRLDiscriminatorConfig config = {},
                      std::function<bool(const trajectory_type &)> ended = {});

    ///
    /// \brief Train on the expert's steps against `policy`'s, with `log_prob` the log-probabilities
    /// of the policy as it is now, and return how well it told them apart. Throws
    /// std::invalid_argument for no steps of the policy.
    ///
    AIRLStats update(const Transitions &policy, const LogProbFn &log_prob);

    ///
    /// \brief The recovered reward of entering `state`, \f$g(s')\f$
    ///
    real_t reward(const state_type &state) const;

    ///
    /// \brief The shaping, \f$h(s)\f$
    ///
    real_t shaping(const state_type &state) const;

    ///
    /// \brief \f$f(s, a, s') = g(s') + \gamma h(s') - h(s)\f$, without \f$h(s')\f$ when the step
    /// ended the episode at a terminal state
    ///
    real_t f(const state_type &state, const state_type &next, bool terminal) const;

    uint_t n_expert_steps() const noexcept { return expert_actions_.size(0); }
    const AIRLDiscriminatorConfig &config() const noexcept { return config_; }

  private:
    struct Batch
    {
        torch_tensor_t states;      // all the components, for the policy
        torch_tensor_t inputs;      // the states, standardised
        torch_tensor_t next_inputs; // the same, of the states entered
        torch_tensor_t terminals;   // 1 for a step that ended the episode at a terminal state
        torch_tensor_t actions;
    };

    Batch batch_(const std::vector<state_type> &states, const std::vector<action_type> &actions,
                 const std::vector<state_type> &next_states,
                 const std::vector<bool> &terminals) const;
    torch_tensor_t raw_(const std::vector<state_type> &states) const;
    torch_tensor_t standardised_(const std::vector<state_type> &states) const
    {
        return (raw_(states) - mean_) / scale_;
    }
    torch_tensor_t g_of_(const torch_tensor_t &x) const
    {
        return g_->forward(x.index_select(1, g_index_)).squeeze(1);
    }
    torch_tensor_t h_of_(const torch_tensor_t &x) const
    {
        return h_->forward(x.index_select(1, h_index_)).squeeze(1);
    }
    torch_tensor_t index_of_(const std::vector<uint_t> &components) const;
    torch_tensor_t f_(const torch_tensor_t &inputs, const torch_tensor_t &next_inputs,
                      const torch_tensor_t &terminals) const;
    static torch::nn::Sequential network_(int64_t n_inputs, const std::vector<uint_t> &hidden);

    uint_t n_inputs_;
    uint_t n_actions_;
    AIRLDiscriminatorConfig config_;
    torch_tensor_t g_index_;
    torch_tensor_t h_index_;
    mutable torch::nn::Sequential g_{nullptr};
    mutable torch::nn::Sequential h_{nullptr};
    std::unique_ptr<torch::optim::Adam> optimiser_;
    torch_tensor_t mean_;
    torch_tensor_t scale_;
    Batch expert_;
    torch_tensor_t expert_actions_;
    std::mt19937_64 rng_;
};

inline torch::nn::Sequential AIRLDiscriminator::network_(int64_t n_inputs,
                                                         const std::vector<uint_t> &hidden)
{
    torch::nn::Sequential net;
    auto width = n_inputs;
    for (const auto h : hidden)
    {
        net->push_back(torch::nn::Linear(width, static_cast<int64_t>(h)));
        net->push_back(torch::nn::Tanh());
        width = static_cast<int64_t>(h);
    }
    net->push_back(torch::nn::Linear(width, 1));
    return net;
}

inline AIRLDiscriminator::AIRLDiscriminator(const demonstrations_type &expert, uint_t n_inputs,
                                            uint_t n_actions, AIRLDiscriminatorConfig config,
                                            std::function<bool(const trajectory_type &)> ended)
    : n_inputs_(n_inputs), n_actions_(n_actions), config_(std::move(config)), rng_(config_.seed)
{
    if (n_inputs_ == 0 || n_actions_ < 2)
    {
        throw std::invalid_argument("AIRLDiscriminator: needs inputs and at least two actions");
    }
    if (config_.steps_per_update == 0 || config_.batch_size == 0)
    {
        throw std::invalid_argument(
            "AIRLDiscriminator: steps_per_update and batch_size must be positive");
    }
    if (!(config_.gamma > 0.0 && config_.gamma <= 1.0))
    {
        throw std::invalid_argument("AIRLDiscriminator: gamma must be in (0, 1]");
    }
    g_index_ = index_of_(config_.inputs);
    h_index_ = index_of_(config_.shaping_inputs);

    std::vector<state_type> states, next_states;
    std::vector<action_type> actions;
    std::vector<bool> terminals;
    for (const auto &t : expert)
    {
        const bool end = ended ? ended(t) : true;
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            states.push_back(t.states[i]);
            actions.push_back(t.actions[i]);
            next_states.push_back(t.states[i + 1]);
            terminals.push_back(end && i + 1 == t.n_steps());
        }
    }
    if (actions.empty())
    {
        throw std::invalid_argument("AIRLDiscriminator: no steps of the expert");
    }

    // standardise with the expert's states
    const auto all = raw_(states);
    mean_ = all.mean(0);
    scale_ = all.std(0, /*unbiased=*/false);
    scale_ = torch::where(scale_ > 1.0e-6, scale_, torch::ones_like(scale_));
    expert_ = batch_(states, actions, next_states, terminals);
    expert_actions_ = expert_.actions;

    torch::manual_seed(config_.seed);
    g_ = network_(g_index_.size(0), config_.hidden);
    h_ = network_(h_index_.size(0), config_.hidden);
    g_->to(config_.device);
    h_->to(config_.device);
    std::vector<torch_tensor_t> parameters = g_->parameters();
    for (const auto &p : h_->parameters())
    {
        parameters.push_back(p);
    }
    optimiser_ = std::make_unique<torch::optim::Adam>(
        parameters, torch::optim::AdamOptions(config_.learning_rate));
}

inline torch_tensor_t AIRLDiscriminator::raw_(const std::vector<state_type> &states) const
{
    std::vector<float> values;
    values.reserve(states.size() * n_inputs_);
    for (const auto &s : states)
    {
        if (s.size() != n_inputs_)
        {
            throw std::invalid_argument("AIRLDiscriminator: a state of " +
                                        std::to_string(s.size()) + " components, not " +
                                        std::to_string(n_inputs_));
        }
        values.insert(values.end(), s.begin(), s.end());
    }
    // a copy on the device: values goes away
    return torch::from_blob(values.data(),
                            {static_cast<int64_t>(states.size()), static_cast<int64_t>(n_inputs_)},
                            torch::kFloat)
        .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
}

inline torch_tensor_t AIRLDiscriminator::index_of_(const std::vector<uint_t> &components) const
{
    std::vector<int64_t> index;
    for (const auto i : components)
    {
        if (i >= n_inputs_)
        {
            throw std::invalid_argument("AIRLDiscriminator: no component " + std::to_string(i) +
                                        " in a state of " + std::to_string(n_inputs_));
        }
        index.push_back(static_cast<int64_t>(i));
    }
    if (index.empty())
    {
        for (uint_t i = 0; i < n_inputs_; ++i)
        {
            index.push_back(static_cast<int64_t>(i));
        }
    }
    return torch::tensor(index, torch::kLong).to(config_.device);
}

inline AIRLDiscriminator::Batch AIRLDiscriminator::batch_(
    const std::vector<state_type> &states, const std::vector<action_type> &actions,
    const std::vector<state_type> &next_states, const std::vector<bool> &terminals) const
{
    Batch b;
    b.states = raw_(states);
    b.inputs = (b.states - mean_) / scale_;
    b.next_inputs = standardised_(next_states);
    std::vector<float> ends(terminals.begin(), terminals.end());
    b.terminals = torch::tensor(ends).to(config_.device);
    std::vector<int64_t> a;
    for (const auto action : actions)
    {
        if (action >= n_actions_)
        {
            throw std::invalid_argument("AIRLDiscriminator: no action " + std::to_string(action));
        }
        a.push_back(static_cast<int64_t>(action));
    }
    b.actions = torch::tensor(a, torch::kLong).to(config_.device);
    return b;
}

inline torch_tensor_t AIRLDiscriminator::f_(const torch_tensor_t &inputs,
                                            const torch_tensor_t &next_inputs,
                                            const torch_tensor_t &terminals) const
{
    const auto g = g_of_(next_inputs);
    const auto h = h_of_(inputs);
    const auto h_next = h_of_(next_inputs);
    return g + static_cast<float>(config_.gamma) * (1.0 - terminals) * h_next - h;
}

inline AIRLStats AIRLDiscriminator::update(const Transitions &policy, const LogProbFn &log_prob)
{
    if (policy.empty())
    {
        throw std::invalid_argument("AIRLDiscriminator: no steps of the policy");
    }
    const auto p = batch_(policy.states, policy.actions, policy.next_states, policy.terminals);
    torch_tensor_t expert_log_pi, policy_log_pi;
    {
        torch::NoGradGuard no_grad;
        // the policy may live on another device than the discriminator
        expert_log_pi =
            log_prob(expert_.states, expert_.actions).detach().to(config_.device, torch::kFloat);
        policy_log_pi = log_prob(p.states, p.actions).detach().to(config_.device, torch::kFloat);
    }

    AIRLStats stats;
    {
        torch::NoGradGuard no_grad;
        stats.expert_probability =
            torch::sigmoid(f_(expert_.inputs, expert_.next_inputs, expert_.terminals) -
                           expert_log_pi)
                .mean()
                .item<real_t>();
        stats.policy_probability =
            torch::sigmoid(f_(p.inputs, p.next_inputs, p.terminals) - policy_log_pi)
                .mean()
                .item<real_t>();
    }

    const auto n_expert = expert_.inputs.size(0);
    const auto n_policy = p.inputs.size(0);
    const auto batch = static_cast<int64_t>(config_.batch_size);
    std::uniform_int_distribution<int64_t> pick_expert(0, n_expert - 1);
    std::uniform_int_distribution<int64_t> pick_policy(0, n_policy - 1);
    std::vector<int64_t> e_rows(static_cast<std::size_t>(batch));
    std::vector<int64_t> p_rows(static_cast<std::size_t>(batch));
    real_t total = 0.0;
    g_->train();
    h_->train();
    for (uint_t step = 0; step < config_.steps_per_update; ++step)
    {
        for (int64_t i = 0; i < batch; ++i)
        {
            e_rows[i] = pick_expert(rng_);
            p_rows[i] = pick_policy(rng_);
        }
        const auto e = torch::from_blob(e_rows.data(), {batch}, torch::kLong)
                           .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
        const auto q = torch::from_blob(p_rows.data(), {batch}, torch::kLong)
                           .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
        const auto expert_logits =
            f_(expert_.inputs.index_select(0, e), expert_.next_inputs.index_select(0, e),
               expert_.terminals.index_select(0, e)) -
            expert_log_pi.index_select(0, e);
        const auto policy_logits = f_(p.inputs.index_select(0, q), p.next_inputs.index_select(0, q),
                                      p.terminals.index_select(0, q)) -
                                   policy_log_pi.index_select(0, q);
        const auto on_device = torch::TensorOptions().device(config_.device);
        const auto loss = torch::nn::functional::binary_cross_entropy_with_logits(
                              expert_logits, torch::ones({batch}, on_device)) +
                          torch::nn::functional::binary_cross_entropy_with_logits(
                              policy_logits, torch::zeros({batch}, on_device));
        optimiser_->zero_grad();
        loss.backward();
        optimiser_->step();
        total += loss.item<real_t>();
    }
    g_->eval();
    h_->eval();
    stats.loss = total / static_cast<real_t>(config_.steps_per_update);
    return stats;
}

inline real_t AIRLDiscriminator::reward(const state_type &state) const
{
    torch::NoGradGuard no_grad;
    return g_of_(standardised_({state})).item<real_t>();
}

inline real_t AIRLDiscriminator::shaping(const state_type &state) const
{
    torch::NoGradGuard no_grad;
    return h_of_(standardised_({state})).item<real_t>();
}

inline real_t AIRLDiscriminator::f(const state_type &state, const state_type &next,
                                   bool terminal) const
{
    torch::NoGradGuard no_grad;
    const auto x = standardised_({state});
    const auto y = standardised_({next});
    return f_(x, y, torch::tensor({terminal ? 1.0f : 0.0f}).to(config_.device)).item<real_t>();
}

///
/// \brief The reward of AIRL for an environment wrapped in LearnedReward, of the four-argument
/// form: \f$f(s, a, s') - \log \pi(a \mid s)\f$, the logit of the discriminator, which it also
/// records with the step, so that the steps the policy took while it trained can train the
/// discriminator next.
///
/// `log_prob` gives the log-probabilities of the policy being trained. Copies share the
/// discriminator, the policy and the record, so the wrapper can hold a copy.
///
class AIRLReward
{
  public:
    AIRLReward(const AIRLDiscriminator &discriminator, LogProbFn log_prob)
        : discriminator_(&discriminator), log_prob_(std::move(log_prob)),
          steps_(std::make_shared<Transitions>())
    {
    }

    real_t operator()(const std::vector<real_t> &state, uint_t action,
                      const std::vector<real_t> &next, bool terminal) const
    {
        steps_->add(state, action, next, terminal);
        real_t log_pi = 0.0;
        {
            torch::NoGradGuard no_grad;
            std::vector<float> s(state.begin(), state.end());
            // on the discriminator's device, as update() asks the policy
            const auto device = discriminator_->config().device;
            const auto x =
                torch::from_blob(s.data(), {1, static_cast<int64_t>(s.size())}, torch::kFloat)
                    .to(device, /*non_blocking=*/false, /*copy=*/true);
            log_pi =
                log_prob_(x, torch::tensor({static_cast<int64_t>(action)}, torch::kLong).to(device))
                    .item<real_t>();
        }
        return discriminator_->f(state, next, terminal) - log_pi;
    }

    ///
    /// \brief The steps rewarded since the last clear()
    ///
    const Transitions &steps() const noexcept { return *steps_; }
    void clear() { steps_->clear(); }

  private:
    const AIRLDiscriminator *discriminator_;
    LogProbFn log_prob_;
    std::shared_ptr<Transitions> steps_;
};

} // namespace rl::irl
} // namespace bitrl

#endif // USE_PYTORCH

#endif // BITRL_RL_IRL_AIRL_H
