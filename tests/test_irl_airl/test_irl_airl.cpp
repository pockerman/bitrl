#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/irl/airl.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>
#include <torch/torch.h>

#include <any>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::torch_tensor_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::envs::irl::LearnedReward;
using bitrl::rl::irl::AIRLDiscriminator;
using bitrl::rl::irl::AIRLDiscriminatorConfig;
using bitrl::rl::irl::AIRLReward;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::LogProbFn;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::Transitions;

typedef std::vector<real_t> PoleState;
typedef FeatureGridWorld<1, 3> Corridor;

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

// a policy that pushes either way with probability 1/2
const LogProbFn COIN = [](const torch_tensor_t &states, const torch_tensor_t &)
{ return torch::full({states.size(0)}, std::log(0.5)); };

// steps of the coin, from the starts of CartPole
Transitions coin_steps(uint_t n_episodes)
{
    auto pole = made();
    std::mt19937_64 rng(4);
    Transitions steps;
    const auto episodes = record_demonstrations(
        pole, [&rng](const PoleState &) { return uint_t(rng() % 2); }, n_episodes, 100);
    for (const auto &t : episodes)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            steps.add(t.states[i], t.actions[i], t.states[i + 1], i + 1 == t.n_steps());
        }
    }
    return steps;
}

} // namespace

TEST(TestLearnedReward, TellsAFourArgumentRewardWhetherTheStepEndedTheEpisode)
{
    // S . G: east twice reaches the goal, a terminal state; with max_steps 1 the first step is cut
    // short instead
    const auto corridor = [](uint_t max_steps)
    {
        Corridor env;
        env.make("v0",
                 {{"map", std::any(std::vector<std::string>{"S.G"})},
                  {"slip", std::any(real_t{0.0})},
                  {"max_steps", std::any(max_steps)}},
                 {});
        return env;
    };
    const auto reward = [](uint_t, uint_t, uint_t s_next, bool terminal)
    { return static_cast<real_t>(s_next) + (terminal ? 100.0 : 0.0); };

    LearnedReward to_goal(corridor(10), reward);
    to_goal.reset(0);
    auto step = to_goal.step(Corridor::EAST);
    EXPECT_DOUBLE_EQ(step.reward(), 1.0);
    step = to_goal.step(Corridor::EAST);
    EXPECT_TRUE(step.done());
    EXPECT_DOUBLE_EQ(step.reward(), 102.0);

    LearnedReward cut(corridor(1), reward);
    cut.reset(0);
    step = cut.step(Corridor::EAST);
    EXPECT_TRUE(step.done());
    EXPECT_DOUBLE_EQ(step.reward(), 1.0);

    // the dynamics carry the same flag: the outcome that enters the goal is terminal
    const auto outcomes = to_goal.p(Corridor::state(0, 1), Corridor::EAST);
    ASSERT_EQ(outcomes.size(), 1u);
    EXPECT_DOUBLE_EQ(std::get<2>(outcomes[0]), 102.0);
}

TEST(TestAIRLDiscriminator, FIsTheRewardAndTheShaping)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    AIRLDiscriminatorConfig config;
    config.gamma = 0.9;
    AIRLDiscriminator discriminator(demos, 4, 2, config);
    const auto &s = demos[0].states[5];
    const auto &next = demos[0].states[6];
    EXPECT_NEAR(discriminator.f(s, next, false),
                discriminator.reward(next) + 0.9 * discriminator.shaping(next) -
                    discriminator.shaping(s),
                1e-5);
    EXPECT_NEAR(discriminator.f(s, next, true),
                discriminator.reward(next) - discriminator.shaping(s), 1e-5);
}

TEST(TestAIRLDiscriminator, TheRewardAndTheShapingReadTheirOwnComponents)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    AIRLDiscriminatorConfig config;
    config.inputs = {0};                  // g: the position of the cart only
    config.shaping_inputs = {0, 1, 2, 3}; // h: the whole state
    AIRLDiscriminator discriminator(demos, 4, 2, config);

    auto s = demos[0].states[5];
    auto other = s;
    other[2] += 0.05; // another angle of the pole, the same position of the cart
    EXPECT_DOUBLE_EQ(discriminator.reward(s), discriminator.reward(other));
    EXPECT_NE(discriminator.shaping(s), discriminator.shaping(other));

    config.shaping_inputs = {4};
    EXPECT_THROW(AIRLDiscriminator(demos, 4, 2, config), std::invalid_argument);
}

TEST(TestAIRLDiscriminator, TellsTheExpertFromACoin)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(2);
    AIRLDiscriminator discriminator(demos, 4, 2);
    EXPECT_EQ(discriminator.n_expert_steps(), demos.n_steps());
    const auto coin = coin_steps(20);
    const auto first = discriminator.update(coin, COIN);
    for (uint_t k = 0; k < 60; ++k)
    {
        discriminator.update(coin, COIN);
    }
    const auto last = discriminator.update(coin, COIN);
    EXPECT_LT(last.loss, first.loss);
    EXPECT_GT(last.expert_probability, last.policy_probability + 0.2);
}

TEST(TestAIRLReward, RecordsTheStepsAndPaysTheLogitOfD)
{
    torch::set_num_threads(1);
    const auto demos = expert_demonstrations(1);
    AIRLDiscriminator discriminator(demos, 4, 2);
    AIRLReward reward(discriminator, COIN);
    LearnedReward<CartPole, AIRLReward> env(made(), reward);

    auto step = env.reset();
    for (uint_t k = 0; k < 4; ++k)
    {
        const auto state = step.observation();
        step = env.step(k % 2);
        EXPECT_NEAR(step.reward(),
                    discriminator.f(state, step.observation(), false) - std::log(0.5), 1e-5);
    }
    ASSERT_EQ(reward.steps().size(), 4u);
    EXPECT_EQ(env.reward().steps().actions[1], 1u);
    EXPECT_FALSE(reward.steps().terminals[3]);
    reward.clear();
    EXPECT_TRUE(env.reward().steps().empty());
}

TEST(TestAIRLDiscriminator, RejectsBadInputs)
{
    const auto demos = expert_demonstrations(1);
    EXPECT_THROW(AIRLDiscriminator(Demonstrations<PoleState, uint_t>{}, 4, 2),
                 std::invalid_argument);
    EXPECT_THROW(AIRLDiscriminator(demos, 3, 2), std::invalid_argument);
    AIRLDiscriminatorConfig config;
    config.inputs = {0, 4};
    EXPECT_THROW(AIRLDiscriminator(demos, 4, 2, config), std::invalid_argument);
    config = {};
    config.gamma = 0.0;
    EXPECT_THROW(AIRLDiscriminator(demos, 4, 2, config), std::invalid_argument);

    AIRLDiscriminator discriminator(demos, 4, 2);
    EXPECT_THROW(discriminator.update(Transitions{}, COIN), std::invalid_argument);
    Transitions bad;
    bad.add(demos[0].states[0], 3, demos[0].states[1], false);
    EXPECT_THROW(discriminator.update(bad, COIN), std::invalid_argument);
}

TEST(TestAIRLDiscriminator, UpdatesOnEachDevice)
{
    const auto demos = expert_demonstrations(2);
    const auto coin = coin_steps(2);
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        AIRLDiscriminatorConfig config;
        config.device = device;
        AIRLDiscriminator discriminator(demos, 4, 2, config);
        // COIN answers on the CPU, whatever device it is asked on
        const auto stats = discriminator.update(coin, COIN);
        EXPECT_TRUE(std::isfinite(stats.loss));
        const auto &s = demos[0].states[0];
        EXPECT_TRUE(std::isfinite(discriminator.f(s, demos[0].states[1], false)));

        AIRLReward reward(discriminator, COIN);
        EXPECT_TRUE(std::isfinite(reward(s, 0, demos[0].states[1], false)));
    }
}
