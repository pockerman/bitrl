#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"

#ifdef USE_PYTORCH

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace bitrl
{
namespace rl::algos::pg
{

RecurrentMemory RecurrentMemory::rows(const torch_tensor_t &index) const
{
    return {h.index_select(0, index), c.numel() > 0 ? c.index_select(0, index) : c};
}

RecurrentMemory RecurrentMemory::detached() const { return {h.detach(), c.detach()}; }

RecurrentActorCriticImpl::RecurrentActorCriticImpl(uint_t n_inputs, uint_t n_actions,
                                                   uint_t hidden_size, MemoryCell cell,
                                                   uint_t n_critic_inputs)
    : n_inputs_(n_inputs), n_actions_(n_actions), hidden_size_(hidden_size), cell_(cell),
      n_critic_inputs_(n_critic_inputs)
{
    if (n_inputs == 0 || n_actions == 0 || hidden_size == 0)
    {
        throw std::invalid_argument(
            "RecurrentActorCritic: n_inputs, n_actions and hidden_size must be positive");
    }
    const auto in = static_cast<int64_t>(n_inputs);
    const auto h = static_cast<int64_t>(hidden_size);
    encoder_ = register_module("encoder", torch::nn::Linear(in, h));
    switch (cell)
    {
    case MemoryCell::NONE:
        feed_forward_ = register_module("feed_forward", torch::nn::Linear(h, h));
        break;
    case MemoryCell::GRU:
        gru_ = register_module("gru", torch::nn::GRUCell(h, h));
        break;
    case MemoryCell::LSTM:
        lstm_ = register_module("lstm", torch::nn::LSTMCell(h, h));
        break;
    }
    policy_ = register_module("policy", torch::nn::Linear(h, static_cast<int64_t>(n_actions)));
    if (n_critic_inputs > 0)
    {
        critic_in_ = register_module("critic_in",
                                     torch::nn::Linear(static_cast<int64_t>(n_critic_inputs), h));
        critic_hidden_ = register_module("critic_hidden", torch::nn::Linear(h, h));
    }
    value_ = register_module("value", torch::nn::Linear(h, 1));

    // the usual start of PPO: orthogonal weights, and a policy head so small that every action
    // starts about as likely as every other
    torch::NoGradGuard no_grad;
    torch::nn::init::orthogonal_(encoder_->weight, std::sqrt(2.0));
    torch::nn::init::zeros_(encoder_->bias);
    if (feed_forward_)
    {
        torch::nn::init::orthogonal_(feed_forward_->weight, std::sqrt(2.0));
        torch::nn::init::zeros_(feed_forward_->bias);
    }
    for (const auto &layer : {critic_in_, critic_hidden_})
    {
        if (layer)
        {
            torch::nn::init::orthogonal_(layer->weight, std::sqrt(2.0));
            torch::nn::init::zeros_(layer->bias);
        }
    }
    torch::nn::init::orthogonal_(policy_->weight, 0.01);
    torch::nn::init::zeros_(policy_->bias);
    torch::nn::init::orthogonal_(value_->weight, 1.0);
    torch::nn::init::zeros_(value_->bias);
}

RecurrentMemory RecurrentActorCriticImpl::initial_memory(uint_t batch_size) const
{
    const auto b = static_cast<int64_t>(batch_size);
    const auto h = static_cast<int64_t>(hidden_size_);
    const auto options = encoder_->weight.options();
    if (cell_ == MemoryCell::NONE)
    {
        return {torch::zeros({b, 0}, options), torch::zeros({0}, options)};
    }
    return {torch::zeros({b, h}, options),
            cell_ == MemoryCell::LSTM ? torch::zeros({b, h}, options) : torch::zeros({0}, options)};
}

std::tuple<torch_tensor_t, torch_tensor_t, RecurrentMemory>
RecurrentActorCriticImpl::step(const torch_tensor_t &observations, const torch_tensor_t &starts,
                               const RecurrentMemory &memory, const torch_tensor_t &critic_inputs)
{
    const auto x = torch::tanh(encoder_->forward(observations));
    torch_tensor_t out;
    RecurrentMemory next = memory;
    // an episode that starts here starts with an empty memory
    const auto keep = (1.0 - starts).unsqueeze(1);
    switch (cell_)
    {
    case MemoryCell::NONE:
        out = torch::tanh(feed_forward_->forward(x));
        break;
    case MemoryCell::GRU:
        next.h = gru_->forward(x, memory.h * keep);
        out = next.h;
        break;
    case MemoryCell::LSTM:
    {
        auto [h, c] = lstm_->forward(x, std::make_tuple(memory.h * keep, memory.c * keep));
        next.h = h;
        next.c = c;
        out = h;
        break;
    }
    }
    if (!asymmetric())
    {
        return {policy_->forward(out), value_->forward(out).squeeze(-1), next};
    }
    if (!critic_inputs.defined() || critic_inputs.dim() != 2 ||
        critic_inputs.size(1) != static_cast<int64_t>(n_critic_inputs_))
    {
        throw std::invalid_argument("RecurrentActorCritic: an asymmetric network needs [B, " +
                                    std::to_string(n_critic_inputs_) + "] critic inputs");
    }
    const auto v =
        torch::tanh(critic_hidden_->forward(torch::tanh(critic_in_->forward(critic_inputs))));
    return {policy_->forward(out), value_->forward(v).squeeze(-1), next};
}

std::tuple<torch_tensor_t, torch_tensor_t>
RecurrentActorCriticImpl::sequence(const torch_tensor_t &observations, const torch_tensor_t &starts,
                                   RecurrentMemory memory, const torch_tensor_t &critic_inputs)
{
    const auto n_steps = observations.size(0);
    std::vector<torch_tensor_t> logits;
    std::vector<torch_tensor_t> values;
    logits.reserve(n_steps);
    values.reserve(n_steps);
    for (int64_t t = 0; t < n_steps; ++t)
    {
        auto [l, v, next] = step(observations[t], starts[t], memory,
                                 critic_inputs.defined() ? critic_inputs[t] : critic_inputs);
        logits.push_back(l);
        values.push_back(v);
        memory = next;
    }
    return {torch::stack(logits), torch::stack(values)};
}

} // namespace rl::algos::pg
} // namespace bitrl

#endif // USE_PYTORCH
