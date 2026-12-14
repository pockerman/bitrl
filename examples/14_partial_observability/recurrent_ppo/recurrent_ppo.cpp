// A memory that is learned. In masked_cart_pole a policy that saw only the positions of the cart
// and the pole could not balance it, and one that also saw the positions of the step before
// could: the window of observations was its memory, and its length had to be chosen. Here PPO
// trains networks with a memory of their own, a gated recurrent unit (GRU), on the positions
// alone, and compares them with feed-forward networks that see the positions, or a window of
// them, with and without noise.
#include "bitrl/rl/algorithms/pg/recurrent_ppo.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/pomdp/mask_observation.h"
#include "bitrl/envs/pomdp/noisy_observation.h"
#include "bitrl/envs/pomdp/observation_history.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"

#include <torch/torch.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::pomdp::MaskObservation;
using bitrl::envs::pomdp::NoisyObservation;
using bitrl::envs::pomdp::ObservationHistory;
using bitrl::envs::pomdp::ObservationWrapper;
using namespace bitrl::rl::algos::pg;

const uint_t MAX_STEPS = 500; // 10 s
const uint_t N_TESTS = 100;
const uint_t N_ENVS = 8;

// Divides every component of the observation by a scale, so that the network sees numbers of
// about [-1, 1]; the scales repeat for an observation longer than they are
template <typename Env>
class Scaled final : public ObservationWrapper<Scaled<Env>, Env, typename Env::state_type>
{
  public:
    typedef ObservationWrapper<Scaled<Env>, Env, typename Env::state_type> base_type;
    typedef typename base_type::observation_type observation_type;
    typedef typename base_type::inner_observation_type inner_observation_type;

    Scaled(Env env, std::vector<real_t> scale) : base_type(std::move(env)), scale_(std::move(scale))
    {
    }

  private:
    friend base_type;

    observation_type begin_episode_(const inner_observation_type &inner, std::optional<uint_t>)
    {
        return observe_(inner);
    }

    observation_type observe_(const inner_observation_type &inner) const
    {
        observation_type out(inner.size());
        for (std::size_t i = 0; i < inner.size(); ++i)
        {
            out[i] = inner[i] / scale_[i % scale_.size()];
        }
        return out;
    }

    std::vector<real_t> scale_;
};

typedef MaskObservation<CartPole> Positions;
typedef NoisyObservation<Positions> NoisyPositions;

template <typename Env> Env made(Env env)
{
    env.make("v1", {{"max_steps", MAX_STEPS}}, {});
    return env;
}

// x [m] and theta [rad], the components the policy sees, brought to about [-1, 1]
const std::vector<real_t> POSITION_SCALE{2.4, 0.21};

// the ways of seeing the cart-pole

// x and theta; the velocities are hidden
Scaled<Positions> positions()
{
    return made(Scaled<Positions>(Positions(CartPole(), {0, 2}), POSITION_SCALE));
}

// [x, theta] of the step before, then of this step
Scaled<ObservationHistory<Positions>> positions_and_previous()
{
    return made(Scaled<ObservationHistory<Positions>>(
        ObservationHistory<Positions>(Positions(CartPole(), {0, 2}), 2), POSITION_SCALE));
}

// x measured with a standard deviation of 10 cm, theta with one of 2 degrees
Scaled<NoisyPositions> noisy_positions()
{
    return made(Scaled<NoisyPositions>(NoisyPositions(Positions(CartPole(), {0, 2}), {0.1, 0.035}),
                                       POSITION_SCALE));
}

// the last 4 noisy measurements
Scaled<ObservationHistory<NoisyPositions>> noisy_last_4()
{
    return made(Scaled<ObservationHistory<NoisyPositions>>(
        ObservationHistory<NoisyPositions>(
            NoisyPositions(Positions(CartPole(), {0, 2}), {0.1, 0.035}), 4),
        POSITION_SCALE));
}

// a way of seeing the cart-pole and the network that acts on it
template <typename MakeEnv> struct Agent
{
    std::string name;
    MakeEnv make;
    MemoryCell cell;
    std::string csv;

    uint_t n_inputs() const
    {
        auto env = make();
        return static_cast<uint_t>(env.reset(0).observation().size());
    }
};

template <typename MakeEnv> Agent(std::string, MakeEnv, MemoryCell, std::string) -> Agent<MakeEnv>;

RecurrentPPOConfig ppo_config()
{
    RecurrentPPOConfig c;
    c.n_steps = 128;
    c.seq_len = 16;
    c.n_epochs = 4;
    c.n_minibatches = 4;
    c.gamma = 0.99;
    c.gae_lambda = 0.95;
    c.clip_epsilon = 0.2;
    c.entropy_coef = 0.01;
    return c;
}

template <typename A> RecurrentActorCritic train(const A &agent, uint_t n_iterations, uint_t seed)
{
    torch::manual_seed(seed);
    RecurrentActorCritic model(agent.n_inputs(), 2, 64, agent.cell);
    torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(1.0e-3));
    std::vector<decltype(agent.make())> envs;
    for (uint_t i = 0; i < N_ENVS; ++i)
    {
        envs.push_back(agent.make());
    }
    RecurrentPPO<decltype(agent.make())> ppo(ppo_config(), model, optimizer);
    std::printf("   %s\n", agent.name.c_str());
    for (uint_t i = 0; i < n_iterations; ++i)
    {
        const auto stats = ppo.iterate(envs);
        if ((i + 1) % 50 == 0 || i + 1 == n_iterations)
        {
            if (stats.n_episodes == 0)
            {
                std::printf("      iteration %4lu: no episode ended, every pole stayed up\n",
                            i + 1);
            }
            else
            {
                std::printf("      iteration %4lu: %3lu episodes, mean %5.1f steps\n", i + 1,
                            stats.n_episodes, stats.mean_length);
            }
        }
    }
    return model;
}

// one episode from a start the agent never trained on, with the most likely action at every
// step and the memory carried from step to step; the first goes to a CSV, drawn from the hidden
// state, which the agent may not see
template <typename A>
uint_t test(const A &agent, RecurrentActorCritic &model, uint_t seed, std::ofstream *csv)
{
    torch::NoGradGuard no_grad;
    auto env = agent.make();
    auto step = env.reset(seed);
    auto memory = model->initial_memory(1);
    auto start = torch::ones({1});
    if (csv)
    {
        *csv << "t,x,theta,force\n";
    }
    uint_t n = 0;
    while (!step.done())
    {
        const auto &o = step.observation();
        auto obs = torch::empty({1, static_cast<int64_t>(o.size())});
        for (std::size_t i = 0; i < o.size(); ++i)
        {
            obs[0][i] = static_cast<float>(o[i]);
        }
        auto [logits, value, next] = model->step(obs, start, memory);
        memory = next;
        start = torch::zeros({1});
        const auto a = static_cast<uint_t>(logits.argmax(-1).item<int64_t>());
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

template <typename A> void evaluate(const A &agent, RecurrentActorCritic &model)
{
    real_t mean_steps = 0.0;
    uint_t balanced = 0;
    for (uint_t i = 0; i < N_TESTS; ++i)
    {
        std::ofstream csv;
        if (i == 0)
        {
            csv.open(agent.csv);
        }
        const uint_t n = test(agent, model, 1000000 + i, i == 0 ? &csv : nullptr);
        mean_steps += static_cast<real_t>(n) / N_TESTS;
        balanced += n == MAX_STEPS ? 1 : 0;
    }
    std::printf("   %-48s %10.1f   %8lu of %lu\n", agent.name.c_str(), mean_steps, balanced,
                N_TESTS);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_iterations = 300;
    uint_t seed = 7;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        if (std::string(argv[i]) == "--iterations")
        {
            n_iterations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (std::string(argv[i]) == "--seed")
        {
            seed = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    // on networks this small libtorch's own threads only cost
    torch::set_num_threads(1);

    const Agent pos{"feed-forward, the positions", positions, MemoryCell::NONE, "ff_positions.csv"};
    const Agent prev{"feed-forward, the positions and the ones before", positions_and_previous,
                     MemoryCell::NONE, "ff_positions_and_previous.csv"};
    const Agent gru{"GRU, the positions", positions, MemoryCell::GRU, "gru_positions.csv"};
    const Agent noisy_ff{"feed-forward, the last 4 noisy positions", noisy_last_4, MemoryCell::NONE,
                         "ff_noisy_last_4.csv"};
    const Agent noisy_gru{"GRU, the noisy positions", noisy_positions, MemoryCell::GRU,
                          "gru_noisy_positions.csv"};

    const auto c = ppo_config();
    std::printf("1. Learning to balance: %lu iterations of %lu steps in each of %lu cart-poles\n",
                n_iterations, c.n_steps, N_ENVS);
    const auto start = std::chrono::steady_clock::now();
    auto m_pos = train(pos, n_iterations, seed);
    auto m_prev = train(prev, n_iterations, seed);
    auto m_gru = train(gru, n_iterations, seed);
    auto m_noisy_ff = train(noisy_ff, n_iterations, seed);
    auto m_noisy_gru = train(noisy_gru, n_iterations, seed);
    std::printf("   in %.1f s\n\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());

    std::printf("2. The learned policies, from %lu starts they never trained on\n", N_TESTS);
    std::printf(
        "   agent                                            mean steps   balanced for 10 s\n");
    evaluate(pos, m_pos);
    evaluate(prev, m_prev);
    evaluate(gru, m_gru);
    evaluate(noisy_ff, m_noisy_ff);
    evaluate(noisy_gru, m_noisy_gru);
    std::printf(
        "   the first start of each is in ff_positions.csv, ff_positions_and_previous.csv,\n"
        "   gru_positions.csv, ff_noisy_last_4.csv and gru_noisy_positions.csv\n");
    return 0;
}
