// Partial observability on CartPole: a policy that sees only the position of the cart and the
// angle of the pole cannot tell where they are going; the observations before tell it, and with
// noisy sensors more of them tell it better. Evolution strategies learn a policy for each way of
// seeing the cart-pole, and the example tests what each learned.
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/pomdp/mask_observation.h"
#include "bitrl/envs/pomdp/noisy_observation.h"
#include "bitrl/envs/pomdp/observation_history.h"
#include "bitrl/rl/algorithms/es/evolution_strategy.h"
#include "bitrl/rl/policies/mlp_policy.h"
#include "bitsim/utils/concurrency/parallel.h"
#include "bitsim/utils/concurrency/thread_pool.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::pomdp::MaskObservation;
using bitrl::envs::pomdp::NoisyObservation;
using bitrl::envs::pomdp::ObservationHistory;
using bitsim::utils::concurrency::task_seed;
using namespace bitrl::rl::algos::es;
using bitrl::rl::policies::MLPPolicy;

const uint_t MAX_STEPS = 500; // 10 s
const uint_t N_TESTS = 100;

typedef MaskObservation<CartPole> Positions;
typedef NoisyObservation<Positions> NoisyPositions;

template <typename Env> Env made(Env env)
{
    env.make("v1", {{"max_steps", MAX_STEPS}}, {});
    return env;
}

// the ways of seeing the cart-pole

CartPole full_state() { return made(CartPole()); }

// x and theta, components 0 and 2; the velocities are hidden
Positions positions() { return made(Positions(CartPole(), {0, 2})); }

// [x, theta] of the step before, then of this step
ObservationHistory<Positions> positions_and_previous()
{
    return made(ObservationHistory<Positions>(Positions(CartPole(), {0, 2}), 2));
}

// x measured with a standard deviation of 10 cm, theta with one of 2 degrees, and the last
// Length measurements
template <uint_t Length> ObservationHistory<NoisyPositions> noisy_positions()
{
    return made(ObservationHistory<NoisyPositions>(
        NoisyPositions(Positions(CartPole(), {0, 2}), {0.1, 0.035}), Length));
}

// a way of seeing: the environment, and the scales that bring its observation to about [-1, 1]
template <typename MakeEnv> struct View
{
    std::string name;
    MakeEnv make;
    std::vector<real_t> scale;
    std::string csv;

    // as many inputs as the observation has components
    uint_t n_inputs() const
    {
        auto env = make();
        return static_cast<uint_t>(env.reset(0).observation().size());
    }

    MLPPolicy net() const { return MLPPolicy({n_inputs(), 8, 2}); }

    // the policy: the scaled observation -> 8 tanh -> push left or right
    auto actor(const MLPPolicy &net, const std::vector<real_t> &p) const
    {
        return [&net, &p, this](const std::vector<real_t> &obs)
        {
            std::vector<real_t> x(obs.size());
            for (std::size_t i = 0; i < obs.size(); ++i)
            {
                x[i] = obs[i] / scale[i % scale.size()]; // the same scales for every observation
            }
            return net.act_discrete(p, x);
        };
    }
};

template <typename MakeEnv>
View(std::string, MakeEnv, std::vector<real_t>, std::string) -> View<MakeEnv>;

ESConfig config()
{
    ESConfig c;
    c.n_pairs = 32;
    c.sigma = 0.1;
    c.learning_rate = 0.03;
    return c;
}

// the fitness of parameters is the number of steps the pole stays up in one episode; both
// members of pair k of generation g start alike
template <typename V> std::vector<real_t> train(const V &view, uint_t generations)
{
    auto &pool = bitsim::utils::concurrency::default_thread_pool();
    const auto net = view.net();
    auto fitness = [&](const std::vector<real_t> &p, uint_t g, uint_t k)
    {
        auto env = view.make();
        return episode_return(env, view.actor(net, p), task_seed(g, k), MAX_STEPS);
    };
    EvolutionStrategy es(config(), net.initial_parameters(1));
    std::printf("   %s: %lu inputs, %lu parameters\n", view.name.c_str(), view.n_inputs(),
                net.n_parameters());
    for (uint_t g = 0; g < generations; ++g)
    {
        const auto r = es.step(fitness, pool);
        if (g % 100 == 0 || g + 1 == generations)
        {
            std::printf("      generation %4lu: mean %5.1f steps, best %3.0f\n", g, r.mean_fitness,
                        r.max_fitness);
        }
    }
    return es.parameters();
}

// one episode from a start the policy never trained on; the first one also goes to a CSV, drawn
// from the hidden state, which the policy may not see
template <typename V>
uint_t test(const V &view, const std::vector<real_t> &p, uint_t seed, std::ofstream *csv)
{
    const auto net = view.net();
    const auto act = view.actor(net, p);
    auto env = view.make();
    auto step = env.reset(seed);
    if (csv)
    {
        *csv << "t,x,theta,force\n";
    }
    uint_t n = 0;
    while (!step.done())
    {
        const auto a = act(step.observation());
        step = env.step(a);
        ++n;
        if (csv)
        {
            std::vector<real_t> s;
            if constexpr (requires { env.hidden_state(); })
            {
                s = env.hidden_state();
            }
            else
            {
                s = step.observation();
            }
            *csv << n * 0.02 << "," << s[0] << "," << s[2] << "," << (a == 1 ? 10.0 : -10.0)
                 << "\n";
        }
    }
    return n;
}

template <typename V> void evaluate(const V &view, const std::vector<real_t> &p)
{
    real_t mean_steps = 0.0;
    uint_t balanced = 0;
    for (uint_t i = 0; i < N_TESTS; ++i)
    {
        std::ofstream csv;
        if (i == 0)
        {
            csv.open(view.csv);
        }
        const uint_t n = test(view, p, task_seed(1000000, i), i == 0 ? &csv : nullptr);
        mean_steps += static_cast<real_t>(n) / N_TESTS;
        balanced += n == MAX_STEPS ? 1 : 0;
    }
    std::printf("   %-40s %10.1f   %8lu of %lu\n", view.name.c_str(), mean_steps, balanced,
                N_TESTS);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t generations = 300;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        if (std::string(argv[i]) == "--generations")
        {
            generations = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }

    // x [m], x_dot [m/s], theta [rad], theta_dot [rad/s]
    const View full{"the full state", full_state, std::vector<real_t>{2.4, 2.0, 0.21, 2.0},
                    "full_state.csv"};
    const View pos{"the positions", positions, std::vector<real_t>{2.4, 0.21}, "positions.csv"};
    const View prev{"the positions and the ones before", positions_and_previous,
                    std::vector<real_t>{2.4, 0.21}, "positions_and_previous.csv"};
    const View noisy2{"noisy positions and the ones before", noisy_positions<2>,
                      std::vector<real_t>{2.4, 0.21}, "noisy_last_2.csv"};
    const View noisy4{"noisy positions and the three before", noisy_positions<4>,
                      std::vector<real_t>{2.4, 0.21}, "noisy_last_4.csv"};

    std::printf("1. Learning to balance, %lu generations of %lu episodes, from\n", generations,
                2 * config().n_pairs);
    const auto start = std::chrono::steady_clock::now();
    const auto p_full = train(full, generations);
    const auto p_pos = train(pos, generations);
    const auto p_prev = train(prev, generations);
    const auto p_noisy2 = train(noisy2, generations);
    const auto p_noisy4 = train(noisy4, generations);
    std::printf("   in %.1f s\n\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());

    std::printf("2. The learned policies, from %lu starts they never trained on\n", N_TESTS);
    std::printf("   what the policy sees                     mean steps   balanced for 10 s\n");
    evaluate(full, p_full);
    evaluate(pos, p_pos);
    evaluate(prev, p_prev);
    evaluate(noisy2, p_noisy2);
    evaluate(noisy4, p_noisy4);
    std::printf("   the first start of each is in full_state.csv, positions.csv,\n"
                "   positions_and_previous.csv, noisy_last_2.csv and noisy_last_4.csv\n");
    return 0;
}
