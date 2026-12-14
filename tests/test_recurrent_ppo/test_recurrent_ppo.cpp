#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/time_step.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"
#include "bitrl/rl/algorithms/pg/recurrent_ppo.h"

#include <gtest/gtest.h>
#include <torch/torch.h>

#include <any>
#include <stdexcept>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::TimeStep;
using bitrl::TimeStepTp;
using bitrl::uint_t;
using namespace bitrl::rl::algos::pg;

// A task that needs a memory: at the first step the agent sees a cue, [1, 0] or [0, 1], then
// [0, 0] for `delay` steps, and at the last step it is paid 1 for the action that matches the
// cue, 0 for the other. Before the last step its actions do nothing.
class CueEnv
{
  public:
    typedef TimeStep<std::vector<real_t>> time_step_type;

    explicit CueEnv(uint_t delay) : delay_(delay) {}

    time_step_type reset(uint_t seed)
    {
        cue_ = seed % 2;
        t_ = 0;
        return time_step_type(TimeStepTp::FIRST, 0.0, observation_());
    }

    time_step_type step(uint_t action)
    {
        ++t_;
        if (t_ <= delay_)
        {
            return time_step_type(TimeStepTp::MID, 0.0, observation_());
        }
        return time_step_type(TimeStepTp::LAST, action == cue_ ? 1.0 : 0.0, observation_(), 1.0,
                              {{"truncated", std::any(false)}});
    }

  protected:
    uint_t delay_;
    uint_t cue_{0};
    uint_t t_{0};

  private:
    std::vector<real_t> observation_() const
    {
        if (t_ == 0)
        {
            return cue_ == 0 ? std::vector<real_t>{1.0, 0.0} : std::vector<real_t>{0.0, 1.0};
        }
        return {0.0, 0.0};
    }
};

// the cue task, with what the agent does not see for an asymmetric critic: the cue all along,
// and how far the episode has got
class PrivilegedCueEnv : public CueEnv
{
  public:
    using CueEnv::CueEnv;

    std::vector<real_t> hidden_state() const
    {
        return {static_cast<real_t>(cue_), static_cast<real_t>(t_) / static_cast<real_t>(delay_)};
    }
};

// the mean return of the last iterations of a training on the cue task; with
// `asymmetric` the critic reads the hidden state
real_t train_on_cue(MemoryCell cell, uint_t delay, uint_t n_iterations, bool asymmetric = false)
{
    // on networks this small libtorch's own threads only cost
    torch::set_num_threads(1);
    torch::manual_seed(3);
    RecurrentActorCritic model(2, 2, 32, cell, asymmetric ? 2 : 0);
    torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(3.0e-3));
    RecurrentPPOConfig config;
    config.n_steps = 64;
    config.seq_len = 16;
    config.n_minibatches = 2;
    std::vector<PrivilegedCueEnv> envs(8, PrivilegedCueEnv(delay));
    RecurrentPPO<PrivilegedCueEnv> ppo(config, model, optimizer);
    real_t last = 0.0;
    uint_t n_last = 0;
    for (uint_t i = 0; i < n_iterations; ++i)
    {
        const auto stats = ppo.iterate(envs);
        if (i + 10 >= n_iterations)
        {
            last += stats.mean_return;
            ++n_last;
        }
    }
    return last / n_last;
}

} // namespace

TEST(TestRecurrentActorCritic, Shapes)
{
    torch::manual_seed(0);
    for (const auto cell : {MemoryCell::NONE, MemoryCell::GRU, MemoryCell::LSTM})
    {
        RecurrentActorCritic model(3, 2, 8, cell);
        auto memory = model->initial_memory(5);
        const auto obs = torch::randn({5, 3});
        const auto starts = torch::zeros({5});
        auto [logits, values, next] = model->step(obs, starts, memory);
        EXPECT_EQ(logits.sizes(), (std::vector<int64_t>{5, 2}));
        EXPECT_EQ(values.sizes(), (std::vector<int64_t>{5}));
        EXPECT_EQ(next.h.size(0), 5);
        EXPECT_EQ(next.h.size(1), cell == MemoryCell::NONE ? 0 : 8);
        EXPECT_EQ(next.c.numel(), cell == MemoryCell::LSTM ? 40 : 0);

        auto [seq_logits, seq_values] =
            model->sequence(torch::randn({4, 5, 3}), torch::zeros({4, 5}), memory);
        EXPECT_EQ(seq_logits.sizes(), (std::vector<int64_t>{4, 5, 2}));
        EXPECT_EQ(seq_values.sizes(), (std::vector<int64_t>{4, 5}));
    }
    EXPECT_THROW(RecurrentActorCritic(0, 2), std::invalid_argument);
}

TEST(TestRecurrentActorCritic, AnAsymmetricCriticReadsItsOwnInputs)
{
    torch::manual_seed(2);
    for (const auto cell : {MemoryCell::NONE, MemoryCell::GRU, MemoryCell::LSTM})
    {
        RecurrentActorCritic model(3, 2, 8, cell, 4);
        EXPECT_TRUE(model->asymmetric());
        EXPECT_EQ(model->n_critic_inputs(), 4u);
        auto memory = model->initial_memory(5);
        const auto obs = torch::randn({5, 3});
        const auto starts = torch::zeros({5});
        const auto critic = torch::randn({5, 4});
        auto [logits, values, next] = model->step(obs, starts, memory, critic);
        EXPECT_EQ(logits.sizes(), (std::vector<int64_t>{5, 2}));
        EXPECT_EQ(values.sizes(), (std::vector<int64_t>{5}));

        // the policy does not see the critic inputs, the value sees nothing else
        auto [other_logits, other_values, other_next] =
            model->step(obs, starts, memory, torch::randn({5, 4}));
        EXPECT_TRUE(torch::allclose(logits, other_logits));
        EXPECT_FALSE(torch::allclose(values, other_values));
        auto [moved_logits, moved_values, moved_next] =
            model->step(torch::randn({5, 3}), starts, memory, critic);
        EXPECT_TRUE(torch::allclose(values, moved_values));

        auto [seq_logits, seq_values] = model->sequence(
            torch::randn({4, 5, 3}), torch::zeros({4, 5}), memory, torch::randn({4, 5, 4}));
        EXPECT_EQ(seq_values.sizes(), (std::vector<int64_t>{4, 5}));

        EXPECT_THROW(model->step(obs, starts, memory), std::invalid_argument);
        EXPECT_THROW(model->step(obs, starts, memory, torch::randn({5, 3})), std::invalid_argument);
    }
    RecurrentActorCritic symmetric(3, 2, 8, MemoryCell::GRU);
    EXPECT_FALSE(symmetric->asymmetric());
}

TEST(TestRecurrentActorCritic, ASequenceIsItsStepsAndAStartForgets)
{
    torch::manual_seed(1);
    for (const auto cell : {MemoryCell::GRU, MemoryCell::LSTM})
    {
        RecurrentActorCritic model(3, 2, 8, cell);
        const auto obs = torch::randn({4, 2, 3});
        auto starts = torch::zeros({4, 2});
        starts[2][1] = 1.0; // environment 1 starts an episode at step 2
        auto [seq_logits, seq_values] = model->sequence(obs, starts, model->initial_memory(2));

        auto memory = model->initial_memory(2);
        for (int64_t t = 0; t < 4; ++t)
        {
            auto [l, v, m] = model->step(obs[t], starts[t], memory);
            EXPECT_TRUE(torch::allclose(l, seq_logits[t]));
            EXPECT_TRUE(torch::allclose(v, seq_values[t]));
            memory = m;
        }

        // from step 2 on, environment 1 is as if it started there with an empty memory
        auto [fresh_logits, fresh_values] =
            model->sequence(obs.slice(0, 2, 4).select(1, 1).unsqueeze(1), torch::zeros({2, 1}),
                            model->initial_memory(1));
        EXPECT_TRUE(
            torch::allclose(fresh_logits.squeeze(1), seq_logits.slice(0, 2, 4).select(1, 1)));
        // and before step 2 the memory did change what it did
        auto [plain_logits, plain_values] =
            model->sequence(obs.slice(0, 1, 2).select(1, 1).unsqueeze(1), torch::zeros({1, 1}),
                            model->initial_memory(1));
        EXPECT_FALSE(
            torch::allclose(plain_logits.squeeze(1), seq_logits.slice(0, 1, 2).select(1, 1)));
    }
}

TEST(TestRecurrentPPO, AMemoryLearnsTheCueAndNoMemoryCannot)
{
    const auto gru = train_on_cue(MemoryCell::GRU, 5, 80);
    const auto none = train_on_cue(MemoryCell::NONE, 5, 80);
    EXPECT_GT(gru, 0.95);
    EXPECT_LT(none, 0.65);
}

TEST(TestRecurrentPPO, AnAsymmetricCriticStillNeedsAMemoryToAct)
{
    // the critic knows the cue, but only the policy acts, and it sees what the agent sees
    const auto gru = train_on_cue(MemoryCell::GRU, 5, 80, true);
    const auto none = train_on_cue(MemoryCell::NONE, 5, 80, true);
    EXPECT_GT(gru, 0.95);
    EXPECT_LT(none, 0.65);
}

TEST(TestRecurrentPPO, Throws)
{
    RecurrentActorCritic model(2, 2, 8, MemoryCell::GRU);
    torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(1.0e-3));
    RecurrentPPOConfig bad;
    bad.n_steps = 100;
    bad.seq_len = 16;
    EXPECT_THROW(RecurrentPPO<CueEnv>(bad, model, optimizer), std::invalid_argument);

    RecurrentActorCritic three_inputs(3, 2, 8, MemoryCell::GRU);
    RecurrentPPO<CueEnv> ppo(RecurrentPPOConfig{}, three_inputs, optimizer);
    std::vector<CueEnv> envs(2, CueEnv(3));
    EXPECT_THROW(ppo.iterate(envs), std::invalid_argument);
    std::vector<CueEnv> none;
    EXPECT_THROW(ppo.iterate(none), std::invalid_argument);

    // an asymmetric network needs a hidden state, with as many numbers as its critic inputs
    RecurrentActorCritic asymmetric(2, 2, 8, MemoryCell::GRU, 2);
    EXPECT_THROW(RecurrentPPO<CueEnv>(RecurrentPPOConfig{}, asymmetric, optimizer),
                 std::invalid_argument);
    RecurrentActorCritic three_critic_inputs(2, 2, 8, MemoryCell::GRU, 3);
    RecurrentPPO<PrivilegedCueEnv> privileged(RecurrentPPOConfig{}, three_critic_inputs, optimizer);
    std::vector<PrivilegedCueEnv> privileged_envs(2, PrivilegedCueEnv(3));
    EXPECT_THROW(privileged.iterate(privileged_envs), std::invalid_argument);
}
