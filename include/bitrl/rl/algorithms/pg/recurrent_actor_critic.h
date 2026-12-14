#ifndef BITRL_RL_ALGORITHMS_PG_RECURRENT_ACTOR_CRITIC_H
#define BITRL_RL_ALGORITHMS_PG_RECURRENT_ACTOR_CRITIC_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"

#include <torch/torch.h>

#include <tuple>

namespace bitrl
{
namespace rl::algos::pg
{

///
/// \brief The memory of a RecurrentActorCritic
///
enum class MemoryCell
{
    /// no memory: a feed-forward network, which acts on the observation alone
    NONE,
    /// a gated recurrent unit
    GRU,
    /// a long short-term memory
    LSTM
};

///
/// \brief What a RecurrentActorCritic remembers between steps, one row per environment.
///
/// `h` is the hidden state; `c` is the cell state of an LSTM, and has no elements for the
/// other cells.
///
struct RecurrentMemory
{
    torch_tensor_t h;
    torch_tensor_t c;

    ///
    /// \brief The memory of the rows in `index`, a tensor of row numbers
    ///
    RecurrentMemory rows(const torch_tensor_t &index) const;

    ///
    /// \brief A copy that is cut from the graph of the computation that made it
    ///
    RecurrentMemory detached() const;
};

///
/// \brief An actor-critic network for discrete actions, with a memory.
///
/// The observation goes through a layer of `hidden_size` tanh units, then through the memory
/// cell, a GRU or an LSTM of `hidden_size` units, whose output is the input of two heads: the
/// logits of the actions, the policy, and the value of the history so far, the critic. With
/// MemoryCell::NONE a second tanh layer takes the place of the cell, so the network has the
/// same depth and acts on the observation alone.
///
/// With `n_critic_inputs` above zero the network is asymmetric: the critic no longer reads the
/// memory but a state of its own, `n_critic_inputs` numbers that the policy never sees, such as
/// the full state of a simulator during training. It goes through two layers of `hidden_size`
/// tanh units of the critic's own to the value head. The policy is the same as before, and acts
/// on the observations alone, so it can be used where that state is not known; the value is
/// needed only for training. The critic then learns the value of the state, without having to
/// work out the state from the observations first, and its error no longer trains the memory.
///
/// step() takes one step for a batch of environments; sequence() runs a stretch of steps, for
/// training. Both take `starts`, 1 for an environment whose episode starts at that step, and
/// set its memory to zero before the step: an episode never sees the memory of the one before.
///
class RecurrentActorCriticImpl : public torch::nn::Module
{
  public:
    RecurrentActorCriticImpl(uint_t n_inputs, uint_t n_actions, uint_t hidden_size = 64,
                             MemoryCell cell = MemoryCell::GRU, uint_t n_critic_inputs = 0);

    ///
    /// \brief The memory at the start, zeros, for `batch_size` environments
    ///
    RecurrentMemory initial_memory(uint_t batch_size) const;

    ///
    /// \brief One step. `observations` is [B, n_inputs] and `starts` [B]. Returns the logits
    /// [B, n_actions], the values [B] and the memory after the step. An asymmetric network
    /// needs `critic_inputs`, [B, n_critic_inputs]; the others ignore it
    ///
    std::tuple<torch_tensor_t, torch_tensor_t, RecurrentMemory>
    step(const torch_tensor_t &observations, const torch_tensor_t &starts,
         const RecurrentMemory &memory, const torch_tensor_t &critic_inputs = {});

    ///
    /// \brief Steps 0 to T - 1. `observations` is [T, B, n_inputs], `starts` [T, B] and
    /// `memory` the memory before step 0. Returns the logits [T, B, n_actions] and the values
    /// [T, B]. An asymmetric network needs `critic_inputs`, [T, B, n_critic_inputs]
    ///
    std::tuple<torch_tensor_t, torch_tensor_t> sequence(const torch_tensor_t &observations,
                                                        const torch_tensor_t &starts,
                                                        RecurrentMemory memory,
                                                        const torch_tensor_t &critic_inputs = {});

    uint_t n_inputs() const noexcept { return n_inputs_; }
    uint_t n_actions() const noexcept { return n_actions_; }
    uint_t hidden_size() const noexcept { return hidden_size_; }
    MemoryCell cell() const noexcept { return cell_; }
    uint_t n_critic_inputs() const noexcept { return n_critic_inputs_; }

    ///
    /// \brief Whether the critic reads a state of its own instead of the memory
    ///
    bool asymmetric() const noexcept { return n_critic_inputs_ > 0; }

  private:
    uint_t n_inputs_;
    uint_t n_actions_;
    uint_t hidden_size_;
    MemoryCell cell_;
    uint_t n_critic_inputs_;

    torch::nn::Linear encoder_{nullptr};
    torch::nn::Linear feed_forward_{nullptr};
    torch::nn::GRUCell gru_{nullptr};
    torch::nn::LSTMCell lstm_{nullptr};
    torch::nn::Linear policy_{nullptr};
    torch::nn::Linear critic_in_{nullptr};
    torch::nn::Linear critic_hidden_{nullptr};
    torch::nn::Linear value_{nullptr};
};

TORCH_MODULE(RecurrentActorCritic);

} // namespace rl::algos::pg
} // namespace bitrl

#endif // USE_PYTORCH
#endif // BITRL_RL_ALGORITHMS_PG_RECURRENT_ACTOR_CRITIC_H
