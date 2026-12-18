#ifndef BITRL_RL_ALGORITHMS_PG_RECURRENT_PPO_H
#define BITRL_RL_ALGORITHMS_PG_RECURRENT_PPO_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"

#include <torch/torch.h>

#include <algorithm>
#include <any>
#include <cmath>
#include <concepts>
#include <stdexcept>
#include <string>
#include <vector>

namespace bitrl
{
namespace rl::algos::pg
{

///
/// \brief What RecurrentPPO needs from an environment: a vector of numbers as the observation,
/// a discrete action, and reset(seed)
///
template <typename Env>
concept recurrent_ppo_env_concept = requires(Env env, uint_t seed, uint_t a)
{
    {
        env.reset(seed).observation().size()
        } -> std::convertible_to<std::size_t>;
    {
        env.reset(seed).observation()[0]
        } -> std::convertible_to<real_t>;
    {
        env.step(a).reward()
        } -> std::convertible_to<real_t>;
    {
        env.step(a).done()
        } -> std::convertible_to<bool>;
};

///
/// \brief An environment that can tell the critic of an asymmetric network what the agent does
/// not see: hidden_state(), a vector of numbers, such as the state of the innermost environment
/// of an ObservationWrapper
///
template <typename Env>
concept privileged_state_env_concept = requires(const Env &env)
{
    {
        env.hidden_state().size()
        } -> std::convertible_to<std::size_t>;
    {
        env.hidden_state()[0]
        } -> std::convertible_to<real_t>;
};

///
/// \brief The configuration of RecurrentPPO
///
struct RecurrentPPOConfig
{
    ///
    /// \brief The steps every environment takes in an iteration, a multiple of seq_len
    ///
    uint_t n_steps{128};

    ///
    /// \brief The length of the stretches of steps the network is trained on: how far back the
    /// gradient goes through the memory (truncated backpropagation through time)
    ///
    uint_t seq_len{16};

    ///
    /// \brief The passes over the steps of an iteration
    ///
    uint_t n_epochs{4};

    ///
    /// \brief The minibatches of stretches a pass is split into
    ///
    uint_t n_minibatches{4};

    ///
    /// \brief The discount
    ///
    real_t gamma{0.99};

    ///
    /// \brief The lambda of generalized advantage estimation
    ///
    real_t gae_lambda{0.95};

    ///
    /// \brief How far the probability ratio may move from 1 before the objective stops rewarding it
    ///
    real_t clip_epsilon{0.2};

    ///
    /// \brief The weight of the loss of the value
    ///
    real_t value_coef{0.5};

    ///
    /// \brief The weight of the entropy bonus
    ///
    real_t entropy_coef{0.01};

    ///
    /// \brief The largest norm of the gradient, 0 for no clipping
    ///
    real_t max_grad_norm{0.5};

    ///
    /// \brief Whether to normalize the advantages of an iteration
    ///
    bool normalize_advantages{true};

    ///
    /// \brief Whether the value head learns the returns normalized by their running mean and
    /// standard deviation. Without it the error of the value grows with the square of the
    /// returns, and with returns of a hundred it swamps the gradient of the policy, more so when
    /// the gradient is clipped
    ///
    bool normalize_values{true};

    ///
    /// \brief The seed of the first episode; every episode after it gets the next
    ///
    uint_t seed{42};

    ///
    /// \brief The device the network and the rollout's tensors live on
    ///
    torch::Device device{torch::kCPU};
};

///
/// \brief What an iteration of RecurrentPPO did
///
struct RecurrentPPOStats
{
    /// the episodes that ended in the iteration
    uint_t n_episodes{0};
    /// their mean undiscounted return, and their mean length
    real_t mean_return{0.0};
    real_t mean_length{0.0};
    /// the means over the minibatches of the last epoch
    real_t policy_loss{0.0};
    real_t value_loss{0.0};
    real_t entropy{0.0};
    /// an estimate of the KL divergence of the new policy from the old, over the last epoch
    real_t approx_kl{0.0};
};

///
/// \brief Proximal policy optimization with a recurrent policy.
///
/// Every iteration, iterate(envs) has every environment take config().n_steps steps, the
/// network carrying its memory from step to step and resetting it where an episode starts. It
/// keeps the memory at the start of every stretch of config().seq_len steps. Then it computes
/// the advantages with generalized advantage estimation and trains the network for
/// config().n_epochs passes, each over minibatches of stretches: the network runs again over
/// every stretch, from the memory kept at its start, and the clipped objective of PPO, the
/// error of the value and the entropy of the policy give the loss.
///
/// The gradient goes back through the memory as far as the start of a stretch, no further. So
/// the network can learn to remember what it needs for up to seq_len steps; what it remembers
/// for longer it learns only by chance.
///
/// The memory the network kept during the rollout was made by the network as it was before the
/// update; the memory at the start of a stretch is that memory, and the first passes over the
/// stretch start from a memory a little out of date. With stretches of a few dozen steps and a
/// few passes that does no harm.
///
/// With config().normalize_values the value head learns the returns normalized by their running
/// mean and standard deviation, over every return the solver has computed, and its outputs are
/// turned back into returns for the advantages.
///
/// An episode cut short, with `"truncated"` true in the information of its time step, has its
/// last reward topped up with the discounted value of where it was cut: the pole was still up.
///
/// With an asymmetric network, one made with critic inputs, the critic reads
/// env.hidden_state() at every step: the environment must meet privileged_state_env_concept,
/// and its hidden state must have as many numbers as the network has critic inputs. The policy
/// still sees only the observations, so it acts without the hidden state once trained.
///
/// The network must have been made with the number of inputs of the observation and of
/// actions of the environment. Sampling uses libtorch's global generator: call
/// torch::manual_seed() for a run that repeats.
///
/// The network is moved to config.device; the optimizer may be made before, as long as it has
/// not taken a step. The environments stay on the CPU: the observations go to the device a step at
/// a time, and the actions come back.
///
template <recurrent_ppo_env_concept Env> class RecurrentPPO
{
  public:
    RecurrentPPO(const RecurrentPPOConfig &config, RecurrentActorCritic model,
                 torch::optim::Optimizer &optimizer);

    ///
    /// \brief Run an iteration: the rollout of every environment, then the update. The first
    /// iteration starts an episode in every environment; later ones go on where the last
    /// stopped, so pass the same environments every time
    ///
    RecurrentPPOStats iterate(std::vector<Env> &envs);

    const RecurrentPPOConfig &config() const noexcept { return config_; }
    RecurrentActorCritic model() const { return model_; }

  private:
    RecurrentPPOConfig config_;
    RecurrentActorCritic model_;
    torch::optim::Optimizer &optimizer_;

    // what the rollout carries from one iteration to the next
    bool started_{false};
    uint_t next_seed_{0};
    std::vector<std::vector<float>> observations_;
    std::vector<std::vector<float>> critic_inputs_;
    std::vector<float> starts_;
    RecurrentMemory memory_;
    std::vector<real_t> episode_return_;
    std::vector<uint_t> episode_length_;

    // the running mean and variance of the returns, for normalize_values
    double return_mean_{0.0};
    double return_var_{1.0};
    double return_count_{1.0e-4};

    // the value head's output as a return, and a return as the value head's output
    torch_tensor_t to_return_(const torch_tensor_t &v) const
    {
        return config_.normalize_values ? v * static_cast<float>(std::sqrt(return_var_)) +
                                              static_cast<float>(return_mean_)
                                        : v;
    }
    torch_tensor_t from_return_(const torch_tensor_t &r) const
    {
        return config_.normalize_values ? (r - static_cast<float>(return_mean_)) /
                                              static_cast<float>(std::sqrt(return_var_) + 1.0e-8)
                                        : r;
    }
    void update_return_statistics_(const torch_tensor_t &returns);

    torch_tensor_t rows_tensor_(const std::vector<std::vector<float>> &rows) const;
    // tensors of the given type on the device
    torch::TensorOptions options_(torch::ScalarType type) const
    {
        return torch::TensorOptions().dtype(type).device(config_.device);
    }
    torch_tensor_t observations_tensor_() const { return rows_tensor_(observations_); }
    // the critic inputs of every environment, or an undefined tensor for a symmetric network
    torch_tensor_t critic_tensor_() const
    {
        return model_->asymmetric() ? rows_tensor_(critic_inputs_) : torch_tensor_t();
    }
    // what the critic of an asymmetric network reads from an environment, nothing otherwise
    std::vector<float> critic_of_(const Env &env) const
    {
        if constexpr (privileged_state_env_concept<Env>)
        {
            if (model_->asymmetric())
            {
                return to_floats_(env.hidden_state());
            }
        }
        return {};
    }
    torch_tensor_t starts_tensor_() const;

    template <typename Observation> static std::vector<float> to_floats_(const Observation &o)
    {
        std::vector<float> v(o.size());
        for (std::size_t i = 0; i < o.size(); ++i)
        {
            v[i] = static_cast<float>(o[i]);
        }
        return v;
    }

    template <typename TimeStep> static bool truncated_(const TimeStep &step)
    {
        const auto &info = step.info();
        const auto itr = info.find("truncated");
        return itr != info.end() && std::any_cast<bool>(itr->second);
    }
};

template <recurrent_ppo_env_concept Env>
RecurrentPPO<Env>::RecurrentPPO(const RecurrentPPOConfig &config, RecurrentActorCritic model,
                                torch::optim::Optimizer &optimizer)
    : config_(config), model_(std::move(model)), optimizer_(optimizer), next_seed_(config.seed)
{
    // Module::to swaps each parameter's data in place, so the optimizer holds the moved ones
    model_->to(config_.device);
    if (config_.seq_len == 0 || config_.n_steps == 0 || config_.n_steps % config_.seq_len != 0)
    {
        throw std::invalid_argument(
            "RecurrentPPO: n_steps must be a positive multiple of a positive seq_len");
    }
    if (config_.n_epochs == 0 || config_.n_minibatches == 0)
    {
        throw std::invalid_argument("RecurrentPPO: n_epochs and n_minibatches must be positive");
    }
    if (model_->asymmetric() && !privileged_state_env_concept<Env>)
    {
        throw std::invalid_argument("RecurrentPPO: an asymmetric network needs an environment "
                                    "with hidden_state(), a vector of numbers");
    }
}

template <recurrent_ppo_env_concept Env>
torch_tensor_t RecurrentPPO<Env>::rows_tensor_(const std::vector<std::vector<float>> &rows) const
{
    // filled on the CPU, then copied to the device in one go
    const auto b = static_cast<int64_t>(rows.size());
    const auto n = static_cast<int64_t>(rows.front().size());
    auto t = torch::empty({b, n}, torch::kFloat32);
    for (int64_t i = 0; i < b; ++i)
    {
        std::copy(rows[i].begin(), rows[i].end(), t[i].data_ptr<float>());
    }
    return t.to(config_.device);
}

template <recurrent_ppo_env_concept Env> torch_tensor_t RecurrentPPO<Env>::starts_tensor_() const
{
    return torch::tensor(starts_, torch::kFloat32).to(config_.device);
}

template <recurrent_ppo_env_concept Env>
void RecurrentPPO<Env>::update_return_statistics_(const torch_tensor_t &returns)
{
    if (!config_.normalize_values)
    {
        return;
    }
    // the parallel form of Welford's algorithm: merge the mean and variance of the batch
    const double n = static_cast<double>(returns.numel());
    const double mean = returns.mean().template item<double>();
    const double var = returns.var(/*unbiased*/ false).template item<double>();
    const double total = return_count_ + n;
    const double delta = mean - return_mean_;
    return_mean_ += delta * n / total;
    const double m2 =
        return_var_ * return_count_ + var * n + delta * delta * return_count_ * n / total;
    return_var_ = std::max(m2 / total, 1.0e-8);
    return_count_ = total;
}

template <recurrent_ppo_env_concept Env>
RecurrentPPOStats RecurrentPPO<Env>::iterate(std::vector<Env> &envs)
{
    if (envs.empty())
    {
        throw std::invalid_argument("RecurrentPPO: no environments");
    }
    const auto n_envs = static_cast<uint_t>(envs.size());
    if (!started_)
    {
        observations_.clear();
        critic_inputs_.clear();
        for (auto &env : envs)
        {
            observations_.push_back(to_floats_(env.reset(next_seed_++).observation()));
            critic_inputs_.push_back(critic_of_(env));
        }
        if (observations_.front().size() != model_->n_inputs())
        {
            throw std::invalid_argument(
                "RecurrentPPO: the network has " + std::to_string(model_->n_inputs()) +
                " inputs and the observation " + std::to_string(observations_.front().size()));
        }
        if (model_->asymmetric() && critic_inputs_.front().size() != model_->n_critic_inputs())
        {
            throw std::invalid_argument("RecurrentPPO: the network has " +
                                        std::to_string(model_->n_critic_inputs()) +
                                        " critic inputs and the hidden state " +
                                        std::to_string(critic_inputs_.front().size()));
        }
        starts_.assign(n_envs, 1.0f);
        memory_ = model_->initial_memory(n_envs);
        episode_return_.assign(n_envs, 0.0);
        episode_length_.assign(n_envs, 0);
        started_ = true;
    }
    else if (observations_.size() != n_envs)
    {
        throw std::invalid_argument("RecurrentPPO: pass the same environments every iteration");
    }

    const auto T = static_cast<int64_t>(config_.n_steps);
    const auto L = static_cast<int64_t>(config_.seq_len);
    const auto B = static_cast<int64_t>(n_envs);
    const auto n_chunks = T / L;
    const auto n_in = static_cast<int64_t>(model_->n_inputs());
    const auto n_critic = static_cast<int64_t>(model_->n_critic_inputs());

    const auto f32 = options_(torch::kFloat32);
    auto obs_buf = torch::empty({T, B, n_in}, f32);
    // the critic inputs of an asymmetric network; for the others no element
    auto critic_buf = torch::empty({T, B, n_critic}, f32);
    auto starts_buf = torch::empty({T, B}, f32);
    auto actions_buf = torch::empty({T, B}, options_(torch::kLong));
    auto logp_buf = torch::empty({T, B}, f32);
    auto values_buf = torch::empty({T, B}, f32);
    auto rewards_buf = torch::zeros({T, B}, f32);
    // the rewards of a step, gathered on the CPU and copied to the device at once
    std::vector<float> step_rewards(static_cast<std::size_t>(B), 0.0f);
    std::vector<RecurrentMemory> chunk_memory;
    chunk_memory.reserve(n_chunks);

    RecurrentPPOStats stats;
    real_t sum_returns = 0.0;
    real_t sum_lengths = 0.0;

    // the rollout
    {
        torch::NoGradGuard no_grad;
        for (int64_t t = 0; t < T; ++t)
        {
            if (t % L == 0)
            {
                chunk_memory.push_back(memory_.detached());
            }
            const auto obs = observations_tensor_();
            const auto starts = starts_tensor_();
            const auto critic = critic_tensor_();
            auto [logits, values, next] = model_->step(obs, starts, memory_, critic);
            const auto log_probs = torch::log_softmax(logits, -1);
            const auto actions = torch::multinomial(log_probs.exp(), 1).squeeze(-1);
            obs_buf[t] = obs;
            if (critic.defined())
            {
                critic_buf[t] = critic;
            }
            starts_buf[t] = starts;
            actions_buf[t] = actions;
            logp_buf[t] = log_probs.gather(-1, actions.unsqueeze(-1)).squeeze(-1);
            values_buf[t] = to_return_(values);
            memory_ = next;

            // the actions come back to the CPU, where the environments are
            const auto actions_cpu = actions.cpu();
            const auto actions_acc = actions_cpu.template accessor<int64_t, 1>();
            for (int64_t b = 0; b < B; ++b)
            {
                const auto step = envs[b].step(static_cast<uint_t>(actions_acc[b]));
                real_t r = step.reward();
                episode_return_[b] += step.reward();
                episode_length_[b] += 1;
                starts_[b] = 0.0f;
                if (step.done())
                {
                    if (truncated_(step))
                    {
                        // the episode did not fail, it was stopped: the value of where it was
                        // stopped is part of its return
                        const auto last = to_floats_(step.observation());
                        const auto last_obs = rows_tensor_({last});
                        const auto zero = torch::zeros({1}, f32);
                        const auto last_critic = critic.defined()
                                                     ? rows_tensor_({critic_of_(envs[b])})
                                                     : torch_tensor_t();
                        auto [l, v, m] = model_->step(
                            last_obs, zero, memory_.rows(torch::tensor({b}).to(config_.device)),
                            last_critic);
                        r += config_.gamma * to_return_(v).template item<float>();
                    }
                    sum_returns += episode_return_[b];
                    sum_lengths += episode_length_[b];
                    stats.n_episodes += 1;
                    episode_return_[b] = 0.0;
                    episode_length_[b] = 0;
                    observations_[b] = to_floats_(envs[b].reset(next_seed_++).observation());
                    starts_[b] = 1.0f;
                }
                else
                {
                    observations_[b] = to_floats_(step.observation());
                }
                critic_inputs_[b] = critic_of_(envs[b]);
                step_rewards[static_cast<std::size_t>(b)] = static_cast<float>(r);
            }
            rewards_buf[t] = torch::tensor(step_rewards, torch::kFloat32).to(config_.device);
        }
    }
    if (stats.n_episodes > 0)
    {
        stats.mean_return = sum_returns / stats.n_episodes;
        stats.mean_length = sum_lengths / stats.n_episodes;
    }

    // generalized advantage estimation, with the value of where the rollout stopped
    torch_tensor_t advantages = torch::zeros({T, B}, f32);
    {
        torch::NoGradGuard no_grad;
        auto [l, last_values, m] =
            model_->step(observations_tensor_(), starts_tensor_(), memory_, critic_tensor_());
        auto next_values = to_return_(last_values);
        // an episode ended after step t if the next step starts one
        auto next_nonterminal = 1.0 - starts_tensor_();
        auto gae = torch::zeros({B}, f32);
        const auto gamma = static_cast<float>(config_.gamma);
        const auto lambda = static_cast<float>(config_.gae_lambda);
        for (int64_t t = T - 1; t >= 0; --t)
        {
            const auto delta =
                rewards_buf[t] + gamma * next_values * next_nonterminal - values_buf[t];
            gae = delta + gamma * lambda * next_nonterminal * gae;
            advantages[t] = gae;
            next_values = values_buf[t];
            next_nonterminal = 1.0 - starts_buf[t];
        }
    }
    const auto returns = advantages + values_buf;
    update_return_statistics_(returns);
    // what the value head learns
    const auto targets = from_return_(returns);
    if (config_.normalize_advantages && advantages.numel() > 1)
    {
        advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8);
    }

    // the stretches: [T, B, ...] to [n_chunks * B, L, ...], stretch k of environment b at
    // k * B + b
    auto by_chunk = [&](const torch_tensor_t &x)
    {
        auto sizes = x.sizes().vec();
        std::vector<int64_t> shape{n_chunks, L};
        shape.insert(shape.end(), sizes.begin() + 1, sizes.end());
        auto y = x.reshape(shape).transpose(1, 2); // [n_chunks, B, L, ...]
        std::vector<int64_t> flat{n_chunks * B, L};
        flat.insert(flat.end(), sizes.begin() + 2, sizes.end());
        return y.reshape(flat);
    };
    const auto c_obs = by_chunk(obs_buf);
    const auto c_critic = by_chunk(critic_buf);
    const auto c_starts = by_chunk(starts_buf);
    const auto c_actions = by_chunk(actions_buf);
    const auto c_logp = by_chunk(logp_buf);
    const auto c_adv = by_chunk(advantages);
    const auto c_returns = by_chunk(targets);
    RecurrentMemory c_memory;
    {
        std::vector<torch_tensor_t> hs;
        std::vector<torch_tensor_t> cs;
        for (const auto &m : chunk_memory)
        {
            hs.push_back(m.h);
            cs.push_back(m.c);
        }
        c_memory.h = torch::cat(hs, 0);
        c_memory.c =
            chunk_memory.front().c.numel() > 0 ? torch::cat(cs, 0) : chunk_memory.front().c;
    }

    const auto n_seqs = n_chunks * B;
    const auto mb_size = std::max<int64_t>(1, n_seqs / static_cast<int64_t>(config_.n_minibatches));
    for (uint_t epoch = 0; epoch < config_.n_epochs; ++epoch)
    {
        const auto order = torch::randperm(n_seqs, options_(torch::kLong));
        real_t policy_loss = 0.0;
        real_t value_loss = 0.0;
        real_t entropy = 0.0;
        real_t approx_kl = 0.0;
        uint_t n_mb = 0;
        for (int64_t first = 0; first < n_seqs; first += mb_size)
        {
            const auto idx = order.slice(0, first, std::min(first + mb_size, n_seqs));
            // [M, L, ...] to [L, M, ...]
            const auto obs = c_obs.index_select(0, idx).transpose(0, 1);
            const auto starts = c_starts.index_select(0, idx).transpose(0, 1);
            const auto actions = c_actions.index_select(0, idx).transpose(0, 1);
            const auto old_logp = c_logp.index_select(0, idx).transpose(0, 1);
            const auto adv = c_adv.index_select(0, idx).transpose(0, 1);
            const auto ret = c_returns.index_select(0, idx).transpose(0, 1);

            const auto critic = model_->asymmetric() ? c_critic.index_select(0, idx).transpose(0, 1)
                                                     : torch_tensor_t();
            auto [logits, values] = model_->sequence(obs, starts, c_memory.rows(idx), critic);
            const auto log_probs = torch::log_softmax(logits, -1);
            const auto logp = log_probs.gather(-1, actions.unsqueeze(-1)).squeeze(-1);
            const auto ratio = (logp - old_logp).exp();
            const auto surr1 = ratio * adv;
            const auto surr2 =
                torch::clamp(ratio, 1.0 - config_.clip_epsilon, 1.0 + config_.clip_epsilon) * adv;
            const auto p_loss = -torch::min(surr1, surr2).mean();
            const auto v_loss = (values - ret).pow(2).mean();
            const auto ent = -(log_probs.exp() * log_probs).sum(-1).mean();
            const auto loss = p_loss + config_.value_coef * v_loss - config_.entropy_coef * ent;

            optimizer_.zero_grad();
            loss.backward();
            if (config_.max_grad_norm > 0.0)
            {
                torch::nn::utils::clip_grad_norm_(model_->parameters(), config_.max_grad_norm);
            }
            optimizer_.step();

            policy_loss += p_loss.template item<float>();
            value_loss += v_loss.template item<float>();
            entropy += ent.template item<float>();
            approx_kl += (old_logp - logp).mean().template item<float>();
            ++n_mb;
        }
        stats.policy_loss = policy_loss / n_mb;
        stats.value_loss = value_loss / n_mb;
        stats.entropy = entropy / n_mb;
        stats.approx_kl = approx_kl / n_mb;
    }
    return stats;
}

} // namespace rl::algos::pg
} // namespace bitrl

#endif // USE_PYTORCH
#endif // BITRL_RL_ALGORITHMS_PG_RECURRENT_PPO_H
