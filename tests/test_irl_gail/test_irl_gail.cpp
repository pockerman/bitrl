#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/gail.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>
#include <torch/torch.h>

#include <any>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::irl::LearnedReward;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::GAILDiscriminator;
using bitrl::rl::irl::GAILDiscriminatorConfig;
using bitrl::rl::irl::GAILReward;
using bitrl::rl::irl::GAILRewardForm;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::StateActionPairs;

typedef std::vector<real_t> PoleState;

uint_t expert(const PoleState &s)
{
    return s[2] + 0.5 * s[3] + 0.05 * s[0] + 0.2 * s[1] > 0.0 ? 1 : 0;
}

CartPole made()
{
    CartPole pole;
    pole.make("v1", {{"max_steps", std::any(uint_t{200})}}, {{"seed", std::any(uint_t{0})}});
    return pole;
}

Demonstrations<PoleState, uint_t> expert_demonstrations(uint_t n)
{
    auto pole = made();
    return record_demonstrations(pole, expert, n, 0);
}

// the expert's states, with the other action
StateActionPairs flipped(const Demonstrations<PoleState, uint_t> &demos)
{
    StateActionPairs pairs;
    for (const auto &t : demos)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            pairs.add(t.states[i], 1 - t.actions[i]);
        }
    }
    return pairs;
}

} // namespace

TEST(TestGAILDiscriminator, TellsTheExpertFromAnotherPolicy)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(2);
    GAILDiscriminator discriminator(demos, 4, 2);
    EXPECT_EQ(discriminator.n_expert_pairs(), demos.n_steps());

    const auto other = flipped(demos);
    const auto first = discriminator.update(other);
    EXPECT_GT(first.loss, 0.0);
    for (uint_t k = 0; k < 40; ++k)
    {
        discriminator.update(other);
    }
    const auto last = discriminator.update(other);
    EXPECT_LT(last.loss, first.loss);
    EXPECT_GT(last.expert_probability, 0.8);
    EXPECT_LT(last.policy_probability, 0.2);
    EXPECT_GT(last.expert_probability - last.policy_probability,
              first.expert_probability - first.policy_probability);

    const auto &t = demos[0];
    EXPECT_GT(discriminator.probability(t.states[10], t.actions[10]), 0.5);
    EXPECT_LT(discriminator.probability(t.states[10], 1 - t.actions[10]), 0.5);
}

TEST(TestGAILDiscriminator, RewardAndLogitAreFunctionsOfD)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    GAILDiscriminator discriminator(demos, 4, 2);
    discriminator.update(flipped(demos));
    const auto &t = demos[0];
    for (uint_t i = 0; i < 20; ++i)
    {
        for (uint_t a = 0; a < 2; ++a)
        {
            const auto d = discriminator.probability(t.states[i], a);
            EXPECT_GT(discriminator.reward(t.states[i], a), 0.0);
            EXPECT_NEAR(discriminator.reward(t.states[i], a), -std::log(1.0 - d), 1e-5);
            EXPECT_NEAR(discriminator.logit(t.states[i], a), std::log(d / (1.0 - d)), 1e-5);
        }
    }
}

TEST(TestGAILDiscriminator, SameSeedSameDiscriminator)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    const auto other = flipped(demos);
    GAILDiscriminator a(demos, 4, 2);
    GAILDiscriminator b(demos, 4, 2);
    a.update(other);
    b.update(other);
    const auto &t = demos[0];
    EXPECT_DOUBLE_EQ(a.probability(t.states[3], 0), b.probability(t.states[3], 0));
}

TEST(TestGAILReward, RecordsThePairsItRewardsAndCopiesShareThem)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    GAILDiscriminator discriminator(demos, 4, 2);
    GAILReward reward(discriminator);
    EXPECT_EQ(reward.form(), GAILRewardForm::SURVIVAL);
    LearnedReward<CartPole, GAILReward> env(made(), reward);

    auto time_step = env.reset();
    for (uint_t k = 0; k < 5; ++k)
    {
        const auto state = time_step.observation();
        time_step = env.step(k % 2);
        EXPECT_NEAR(time_step.reward(), discriminator.reward(state, k % 2), 1e-12);
    }
    // the wrapper holds a copy; the record is the same
    ASSERT_EQ(reward.pairs().size(), 5u);
    EXPECT_EQ(env.reward().pairs().size(), 5u);
    EXPECT_EQ(reward.pairs().actions[3], 1u);
    reward.clear();
    EXPECT_TRUE(env.reward().pairs().empty());

    GAILReward logit(discriminator, GAILRewardForm::LOGIT);
    const auto &s = demos[0].states[0];
    EXPECT_NEAR(logit(s, 1, s), discriminator.logit(s, 1), 1e-12);
}

TEST(TestGAILDiscriminator, RejectsBadInputs)
{
    const auto demos = expert_demonstrations(1);
    EXPECT_THROW(GAILDiscriminator(Demonstrations<PoleState, uint_t>{}, 4, 2),
                 std::invalid_argument);
    EXPECT_THROW(GAILDiscriminator(demos, 3, 2), std::invalid_argument);
    EXPECT_THROW(GAILDiscriminator(demos, 4, 1), std::invalid_argument);
    GAILDiscriminatorConfig config;
    config.steps_per_update = 0;
    EXPECT_THROW(GAILDiscriminator(demos, 4, 2, config), std::invalid_argument);

    GAILDiscriminator discriminator(demos, 4, 2);
    EXPECT_THROW(discriminator.update(StateActionPairs{}), std::invalid_argument);
    StateActionPairs bad;
    bad.add(demos[0].states[0], 2);
    EXPECT_THROW(discriminator.update(bad), std::invalid_argument);
}

TEST(TestGAILDiscriminator, LearnsTheAbsorbingStateFromTheEndings)
{
    torch::set_num_threads(1);
    // the expert's demonstrations run for all 200 steps: cut short, not ended
    const auto demos = expert_demonstrations(2);
    GAILDiscriminatorConfig config;
    config.absorbing = true;
    const auto cut_short = [](const auto &t) { return t.n_steps() < 200; };
    GAILDiscriminator discriminator(demos, 4, 2, config, cut_short);
    EXPECT_EQ(discriminator.n_expert_pairs(), demos.n_steps());
    EXPECT_EQ(discriminator.n_expert_absorbing(), 0u);

    // without `ended`, every demonstration is taken to end at a terminal state
    EXPECT_EQ(GAILDiscriminator(demos, 4, 2, config).n_expert_absorbing(), 2u);

    // a policy that ends its episodes
    auto other = flipped(demos);
    for (uint_t k = 0; k < 20; ++k)
    {
        other.add_absorbing();
    }
    EXPECT_EQ(other.n_absorbing(), 20u);
    const auto before = discriminator.absorbing_logit();
    for (uint_t k = 0; k < 40; ++k)
    {
        discriminator.update(other);
    }
    EXPECT_LT(discriminator.absorbing_logit(), before);
    EXPECT_LT(discriminator.absorbing_logit(), -2.0);
}

TEST(TestGAILReward, AddsTheAbsorbingStateToTheStepThatEndsTheEpisode)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    GAILDiscriminatorConfig config;
    config.absorbing = true;
    GAILDiscriminator discriminator(demos, 4, 2, config,
                                    [](const auto &t) { return t.n_steps() < 200; });
    auto other = flipped(demos);
    other.add_absorbing();
    discriminator.update(other);

    for (const auto form : {GAILRewardForm::LOGIT, GAILRewardForm::SURVIVAL})
    {
        GAILReward reward(discriminator, form, 0.9);
        EXPECT_DOUBLE_EQ(reward.gamma(), 0.9);
        const auto r_abs = reward.absorbing_reward();
        if (form == GAILRewardForm::LOGIT)
        {
            EXPECT_NEAR(r_abs, discriminator.absorbing_logit(), 1e-12);
        }
        else
        {
            EXPECT_NEAR(r_abs, std::log1p(std::exp(discriminator.absorbing_logit())), 1e-9);
        }

        // always pushing the same way drops the pole within the 200 steps
        LearnedReward<CartPole, GAILReward> env(made(), reward);
        auto time_step = env.reset();
        uint_t steps = 0;
        while (!time_step.done())
        {
            const auto state = time_step.observation();
            time_step = env.step(1);
            ++steps;
            const auto own = form == GAILRewardForm::LOGIT ? discriminator.logit(state, 1)
                                                           : discriminator.reward(state, 1);
            const auto expected = time_step.done() ? own + 0.9 / 0.1 * r_abs : own;
            EXPECT_NEAR(time_step.reward(), expected, 1e-9);
        }
        EXPECT_LT(steps, 200u);
        EXPECT_EQ(reward.pairs().size(), steps + 1);
        EXPECT_EQ(reward.pairs().n_absorbing(), 1u);
        EXPECT_TRUE(reward.pairs().absorbing.back());
    }
}

TEST(TestGAILReward, NoAbsorbingStateUnlessTheDiscriminatorLearnsIt)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    GAILDiscriminator discriminator(demos, 4, 2);
    EXPECT_THROW(discriminator.absorbing_logit(), std::logic_error);
    StateActionPairs pairs = flipped(demos);
    pairs.add_absorbing();
    EXPECT_THROW(discriminator.update(pairs), std::invalid_argument);
    EXPECT_THROW(GAILReward(discriminator, GAILRewardForm::LOGIT, 1.0), std::invalid_argument);

    // a step that ends the episode is rewarded as any other, and nothing more is recorded
    GAILReward reward(discriminator, GAILRewardForm::LOGIT);
    const auto &s = demos[0].states[0];
    EXPECT_NEAR(reward(s, 1, s, true), discriminator.logit(s, 1), 1e-12);
    EXPECT_EQ(reward.pairs().n_absorbing(), 0u);
    EXPECT_EQ(reward.pairs().size(), 1u);
}

TEST(TestGAILDiscriminator, UpdatesOnEachDevice)
{
    const auto demos = expert_demonstrations(2);
    const auto other = flipped(demos);
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        GAILDiscriminatorConfig config;
        config.device = device;
        config.absorbing = true;
        GAILDiscriminator discriminator(demos, 4, 2, config);
        const auto stats = discriminator.update(other);
        EXPECT_TRUE(std::isfinite(stats.loss));
        EXPECT_TRUE(std::isfinite(discriminator.reward(demos[0].states[0], demos[0].actions[0])));
        EXPECT_TRUE(std::isfinite(discriminator.absorbing_logit()));
    }
}
