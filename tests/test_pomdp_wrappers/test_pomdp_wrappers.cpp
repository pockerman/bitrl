#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/pomdp/mask_observation.h"
#include "bitrl/envs/pomdp/noisy_observation.h"
#include "bitrl/envs/pomdp/observation_history.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/rl/algorithms/es/evolution_strategy.h"
#include "bitrl/rl/policies/mlp_policy.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using namespace bitrl::envs::pomdp;

template <typename Env> Env made(Env env)
{
    env.make("v1", {}, {});
    return env;
}

// what the policy sees decides only which way to push: right while the pole leans right
uint_t push_with_the_lean(const std::vector<real_t> &full_state)
{
    return full_state[2] > 0.0 ? 1 : 0;
}

static_assert(!partially_observable_env_concept<CartPole>);
static_assert(partially_observable_env_concept<MaskObservation<CartPole>>);
static_assert(partially_observable_env_concept<NoisyObservation<CartPole>>);
static_assert(partially_observable_env_concept<ObservationHistory<MaskObservation<CartPole>>>);
static_assert(std::is_same_v<ObservationHistory<MaskObservation<CartPole>>::hidden_state_type,
                             CartPole::state_type>);
static_assert(std::is_copy_constructible_v<ObservationHistory<NoisyObservation<CartPole>>>);

} // namespace

TEST(TestMaskObservation, KeepsTheComponentsInTheOrderGiven)
{
    auto env = made(MaskObservation<CartPole>(CartPole(), {2, 0}));
    auto step = env.reset(3);
    for (int i = 0; i < 20 && !step.done(); ++i)
    {
        const auto full = env.hidden_state();
        ASSERT_EQ(step.observation().size(), 2u);
        EXPECT_EQ(step.observation()[0], full[2]);
        EXPECT_EQ(step.observation()[1], full[0]);
        step = env.step(push_with_the_lean(full));
    }
}

TEST(TestMaskObservation, HiddenStateIsTheStateOfTheWrappedEnvironment)
{
    CartPole plain;
    plain.make("v1", {}, {});
    auto env = made(MaskObservation<CartPole>(CartPole(), {0, 2}));

    auto expected = plain.reset(11);
    auto step = env.reset(11);
    while (!expected.done())
    {
        EXPECT_EQ(env.hidden_state(), expected.observation());
        const auto a = push_with_the_lean(expected.observation());
        expected = plain.step(a);
        step = env.step(a);
        EXPECT_EQ(step.reward(), expected.reward());
        EXPECT_EQ(step.type(), expected.type());
    }
    EXPECT_TRUE(step.done());
    EXPECT_EQ(step.get_extra<bool>("truncated"), expected.get_extra<bool>("truncated"));
}

TEST(TestMaskObservation, AnIndexPastTheEndThrows)
{
    auto env = made(MaskObservation<CartPole>(CartPole(), {0, 4}));
    EXPECT_THROW(env.reset(0), std::out_of_range);
}

TEST(TestNoisyObservation, NoNoiseIsTheObservation)
{
    auto env = made(NoisyObservation<CartPole>(CartPole(), 0.0));
    auto step = env.reset(5);
    EXPECT_EQ(step.observation(), env.hidden_state());
    step = env.step(1);
    EXPECT_EQ(step.observation(), env.hidden_state());
}

TEST(TestNoisyObservation, TheSameSeedGivesTheSameNoise)
{
    auto a = made(NoisyObservation<CartPole>(CartPole(), {0.1, 0.0, 0.2, 0.0}, 7));
    auto b = made(NoisyObservation<CartPole>(CartPole(), {0.1, 0.0, 0.2, 0.0}, 7));
    auto c = made(NoisyObservation<CartPole>(CartPole(), {0.1, 0.0, 0.2, 0.0}, 8));
    auto sa = a.reset(1), sb = b.reset(1), sc = c.reset(1);
    EXPECT_EQ(sa.observation(), sb.observation());
    EXPECT_NE(sa.observation(), sc.observation());
    // components without noise are exact
    EXPECT_EQ(sa.observation()[1], a.hidden_state()[1]);
    EXPECT_EQ(sa.observation()[3], a.hidden_state()[3]);

    // reset(seed) starts the noise again; another seed draws other noise
    const auto noise = [&](const std::vector<real_t> &o)
    {
        const auto full = a.hidden_state();
        return std::vector<real_t>{o[0] - full[0], o[2] - full[2]};
    };
    const auto noise1 = noise(sa.observation());
    EXPECT_EQ(noise(a.reset(1).observation()), noise1);
    EXPECT_NE(noise(a.reset(2).observation()), noise1);
}

TEST(TestNoisyObservation, TheNoiseHasTheStandardDeviationGiven)
{
    auto env = made(NoisyObservation<CartPole>(CartPole(), 0.5, 3));
    real_t sum = 0.0, sum2 = 0.0;
    uint_t n = 0;
    for (uint_t episode = 0; episode < 200; ++episode)
    {
        auto step = env.reset(episode);
        for (int i = 0; i < 10 && !step.done(); ++i)
        {
            const auto full = env.hidden_state();
            for (std::size_t k = 0; k < full.size(); ++k)
            {
                const real_t e = step.observation()[k] - full[k];
                sum += e;
                sum2 += e * e;
                ++n;
            }
            step = env.step(push_with_the_lean(full));
        }
    }
    const real_t mean = sum / n;
    EXPECT_NEAR(mean, 0.0, 0.02);
    EXPECT_NEAR(std::sqrt(sum2 / n - mean * mean), 0.5, 0.02);
}

TEST(TestNoisyObservation, RejectsBadStandardDeviations)
{
    EXPECT_THROW(NoisyObservation<CartPole>(CartPole(), std::vector<real_t>{}),
                 std::invalid_argument);
    EXPECT_THROW(NoisyObservation<CartPole>(CartPole(), -0.1), std::invalid_argument);
    auto env = made(NoisyObservation<CartPole>(CartPole(), {0.1, 0.1, 0.1}));
    EXPECT_THROW(env.reset(0), std::invalid_argument);
}

TEST(TestObservationHistory, FillsWithTheFirstObservationAndShiftsByOne)
{
    using Masked = MaskObservation<CartPole>;
    auto env = made(ObservationHistory<Masked>(Masked(CartPole(), {0, 2}), 3));
    auto step = env.reset(4);
    const auto first = step.observation();
    ASSERT_EQ(first.size(), 6u);
    for (std::size_t k = 0; k < 3; ++k)
    {
        EXPECT_EQ(first[2 * k], first[0]);
        EXPECT_EQ(first[2 * k + 1], first[1]);
    }

    auto previous = first;
    for (int i = 0; i < 10 && !step.done(); ++i)
    {
        step = env.step(push_with_the_lean(env.hidden_state()));
        const auto o = step.observation();
        // the older blocks move one place towards the front
        EXPECT_EQ(std::vector<real_t>(o.begin(), o.begin() + 4),
                  std::vector<real_t>(previous.begin() + 2, previous.end()));
        // the newest block is the masked state
        EXPECT_EQ(o[4], env.hidden_state()[0]);
        EXPECT_EQ(o[5], env.hidden_state()[2]);
        previous = o;
    }
    EXPECT_EQ(env.hidden_state().size(), 4u);
}

TEST(TestObservationHistory, ResetStartsAnew)
{
    auto env = made(ObservationHistory<CartPole>(CartPole(), 2));
    env.reset(1);
    env.step(0);
    env.step(1);
    const auto o = env.reset(9).observation();
    EXPECT_EQ(std::vector<real_t>(o.begin(), o.begin() + 4), env.hidden_state());
    EXPECT_EQ(std::vector<real_t>(o.begin() + 4, o.end()), env.hidden_state());
}

TEST(TestObservationHistory, ALengthOfZeroThrows)
{
    EXPECT_THROW(ObservationHistory<CartPole>(CartPole(), 0), std::invalid_argument);
}

TEST(TestObservationWrappers, RunWithTheSolversHelpers)
{
    // the same seed, the same episode, through any number of wrappers
    using Env = ObservationHistory<NoisyObservation<MaskObservation<CartPole>>>;
    auto make = []
    {
        return made(Env(NoisyObservation<MaskObservation<CartPole>>(
                            MaskObservation<CartPole>(CartPole(), {0, 2}), 0.01, 5),
                        2));
    };
    auto a = make(), b = make();
    auto act = [](const std::vector<real_t> &o) -> uint_t { return o[3] > o[1] ? 1 : 0; };
    const real_t ra = bitrl::rl::algos::es::episode_return(a, act, 21, 500);
    const real_t rb = bitrl::rl::algos::es::episode_return(b, act, 21, 500);
    EXPECT_GT(ra, 0.0);
    EXPECT_EQ(ra, rb);
}
