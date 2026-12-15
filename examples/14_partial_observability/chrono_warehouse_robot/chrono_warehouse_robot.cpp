// The warehouse robot of warehouse_robot, now in Project Chrono. The robot is bitsim's
// differential-drive robot: motors that take time to reach a speed, wheels that slip, a body that
// rubs along a shelf it touches. An action is held for a tenth of a second, so the robot needs
// hundreds of them to cross the warehouse, and an episode may last 2000. It has a lidar of 12
// beams and the encoders of its wheels, and does not know where it starts.
//
// PPO trains three agents, as in warehouse_robot: one told its pose; one with a GRU on the beams
// and the odometry; one on the beams and the odometry of the moment. Then the agent that was told
// its pose is given the estimate of a particle filter instead, with 1000 and 3000 particles.
//
// Usage: chrono_warehouse_robot [--iterations 1000] [--seed 7] [--tests 100]

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "chrono_warehouse.h"

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"
#include "bitrl/rl/algorithms/pg/recurrent_ppo.h"
#include "bitsim/estimation/particle_filter.h"
#include "bitsim/utils/logger.h"

#include <torch/torch.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::ObservationWrapper;
using bitsim::estimation::ParticleFilter;
using bitsim::estimation::ParticleFilterConfig;
using chrono_warehouse_robot::ChronoWarehouse;
using namespace bitrl::rl::algos::pg;

const real_t PI = 3.14159265358979323846;
const uint_t N_ENVS = 8;
uint_t N_TESTS = 100;
uint_t N_PARTICLES = 3000; // of the filter; set before a Believed is made
const real_t LR = 1.0e-3;

typedef std::vector<real_t> Observation;

ChronoWarehouse made()
{
    ChronoWarehouse env;
    env.make("v1", {}, {});
    return env;
}

// The pose the robot is told: [x / 8, y / 5, cos yaw, sin yaw], and the beams, to see the shelves
class TruePose final : public ObservationWrapper<TruePose, ChronoWarehouse, Observation>
{
  public:
    typedef ObservationWrapper<TruePose, ChronoWarehouse, Observation> base_type;
    TruePose() : base_type(ChronoWarehouse()) {}

  private:
    friend base_type;
    Observation begin_episode_(const Observation &inner, std::optional<uint_t>)
    {
        return observe_(inner);
    }
    Observation observe_(const Observation &inner) const
    {
        const auto s = this->env().hidden_state();
        Observation o{s[0] / 8.0, s[1] / 5.0, std::cos(s[2]), std::sin(s[2])};
        o.insert(o.end(), inner.begin(), inner.begin() + ChronoWarehouse::N_BEAMS);
        return o;
    }
};

struct Pose
{
    real_t x, y, yaw;
};

// A belief kept with bitsim's particle filter, from the odometry of the encoders, the beams of
// the lidar and the map of the warehouse, given to the agent in the form of TruePose, with the
// filter's estimate for the pose. If no particle explains the beams, the filter starts again
class Believed final : public ObservationWrapper<Believed, ChronoWarehouse, Observation>
{
  public:
    typedef ObservationWrapper<Believed, ChronoWarehouse, Observation> base_type;
    Believed() : base_type(ChronoWarehouse()), pf_(config()) {}

    const ParticleFilter<Pose> &filter() const noexcept { return pf_; }

  private:
    friend base_type;
    ParticleFilter<Pose> pf_;

    static ParticleFilterConfig config()
    {
        ParticleFilterConfig c;
        c.n_particles = N_PARTICLES;
        c.seed = 11;
        return c;
    }

    void start_()
    {
        const auto &world = this->env().world();
        pf_.initialize(
            [&](std::mt19937 &r)
            {
                std::uniform_real_distribution<real_t> x(0.0, world.width());
                std::uniform_real_distribution<real_t> y(0.0, world.height());
                std::uniform_real_distribution<real_t> yaw(-PI, PI);
                while (true)
                {
                    const Pose p{x(r), y(r), yaw(r)};
                    if (world.is_free({p.x, p.y}))
                    {
                        return p;
                    }
                }
            });
    }

    // A beam with no valid return, 0, says nothing
    bool weigh_(const Observation &inner)
    {
        const auto &env = this->env();
        const real_t sigma = 0.5 / ChronoWarehouse::MAX_RANGE;
        return pf_.update(
            [&](const Pose &p)
            {
                if (!env.world().is_free({p.x, p.y}, 0.5 * env.world().robot_radius()))
                {
                    return -std::numeric_limits<real_t>::infinity();
                }
                const auto predicted = env.predicted_ranges(p.x, p.y, p.yaw);
                real_t sum = 0.0;
                for (uint_t i = 0; i < ChronoWarehouse::N_BEAMS; ++i)
                {
                    if (inner[i] <= 0.0)
                    {
                        continue;
                    }
                    const real_t e = (inner[i] - predicted[i] / ChronoWarehouse::MAX_RANGE) / sigma;
                    sum += std::log(std::exp(-0.5 * e * e) + 0.02);
                }
                return sum;
            });
    }

    // What TruePose gives, with the filter's estimate for the pose: the centre and the mean
    // heading of the strongest cluster, the particles within 0.5 m of the best one
    Observation belief_(const Observation &inner) const
    {
        const auto &best = pf_.best();
        const auto near = [&](const Pose &p)
        { return std::hypot(p.x - best.x, p.y - best.y) < 0.5 ? 1.0 : 0.0; };
        const auto in = [&](auto f)
        { return pf_.expectation([&](const Pose &p) { return near(p) * f(p); }); };
        const real_t share = in([](const Pose &) { return 1.0; });
        const real_t mx = in([](const Pose &p) { return p.x; }) / share;
        const real_t my = in([](const Pose &p) { return p.y; }) / share;
        const real_t yaw = std::atan2(in([](const Pose &p) { return std::sin(p.yaw); }),
                                      in([](const Pose &p) { return std::cos(p.yaw); }));
        Observation o{mx / 8.0, my / 5.0, std::cos(yaw), std::sin(yaw)};
        o.insert(o.end(), inner.begin(), inner.begin() + ChronoWarehouse::N_BEAMS);
        return o;
    }

    Observation begin_episode_(const Observation &inner, std::optional<uint_t>)
    {
        start_();
        weigh_(inner);
        return belief_(inner);
    }

    // The odometry moves every particle: half the turn, the drive, the other half of the turn
    Observation observe_(const Observation &inner)
    {
        const real_t d = inner[ChronoWarehouse::N_BEAMS] * ChronoWarehouse::SPEED *
                         ChronoWarehouse::CONTROL_PERIOD;
        const real_t turn = inner[ChronoWarehouse::N_BEAMS + 1] * ChronoWarehouse::TURN_RATE *
                            ChronoWarehouse::CONTROL_PERIOD;
        pf_.predict(
            [&](Pose &p, std::mt19937 &r)
            {
                std::normal_distribution<real_t> n(0.0, 1.0);
                const real_t t = turn * (1.0 + 0.1 * n(r)) + 0.01 * n(r);
                const real_t dd = d * (1.0 + 0.1 * n(r)) + 0.005 * n(r);
                p.yaw += 0.5 * t;
                p.x += dd * std::cos(p.yaw);
                p.y += dd * std::sin(p.yaw);
                p.yaw += 0.5 * t;
            });
        if (!weigh_(inner))
        {
            start_();
            weigh_(inner);
        }
        return belief_(inner);
    }
};

template <typename MakeEnv> struct Agent
{
    std::string name;
    MakeEnv make;
    MemoryCell cell;
    // where the first test episode goes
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
    c.seq_len = 32;
    c.n_epochs = 4;
    c.n_minibatches = 4;
    c.gamma = 0.99;
    c.gae_lambda = 0.95;
    c.entropy_coef = 0.01;
    return c;
}

template <typename A> RecurrentActorCritic train(const A &agent, uint_t n_iterations, uint_t seed)
{
    torch::manual_seed(seed);
    RecurrentActorCritic model(agent.n_inputs(), 3, 64, agent.cell);
    torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(LR));
    std::vector<decltype(agent.make())> envs;
    for (uint_t i = 0; i < N_ENVS; ++i)
    {
        envs.push_back(agent.make());
    }
    RecurrentPPO<decltype(agent.make())> ppo(ppo_config(), model, optimizer);
    std::printf("   %s\n", agent.name.c_str());
    const auto start = std::chrono::steady_clock::now();
    for (uint_t i = 0; i < n_iterations; ++i)
    {
        const auto stats = ppo.iterate(envs);
        if ((i + 1) % 50 == 0 || i + 1 == n_iterations)
        {
            std::printf("      iteration %4lu: %3lu episodes, mean %6.1f steps, return %6.2f\n",
                        i + 1, stats.n_episodes, stats.mean_length, stats.mean_return);
            std::fflush(stdout);
        }
    }
    std::printf("      in %.1f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    return model;
}

struct Outcome
{
    bool reached;
    uint_t n_steps;
    bool crashed;
};

// one episode from a start the agent never trained on, with the most likely action at every
// step. The first of each agent goes to a CSV: the pose at every step and, for an agent with a
// filter, 200 of its particles, drawn by weight
template <typename A>
Outcome test(const A &agent, RecurrentActorCritic &model, uint_t seed, std::ofstream *csv)
{
    torch::NoGradGuard no_grad;
    auto env = agent.make();
    auto step = env.reset(seed);
    std::mt19937 pick_rng(seed);
    const auto record = [&](uint_t n)
    {
        if (!csv)
        {
            return;
        }
        const auto s = env.hidden_state();
        *csv << n << ",pose," << s[0] << "," << s[1] << "," << s[2] << "\n";
        if constexpr (requires { env.filter(); })
        {
            const auto &pf = env.filter();
            std::discrete_distribution<std::size_t> pick(pf.weights().begin(), pf.weights().end());
            for (int i = 0; i < 200; ++i)
            {
                const auto &p = pf.particles()[pick(pick_rng)];
                *csv << n << ",particle," << p.x << "," << p.y << "," << p.yaw << "\n";
            }
        }
    };
    if (csv)
    {
        *csv << "step,kind,x,y,yaw\n";
    }
    record(0);
    auto memory = model->initial_memory(1);
    auto start = torch::ones({1});
    Outcome outcome{false, 0, false};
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
        step = env.step(static_cast<uint_t>(logits.argmax(-1).item<int64_t>()));
        ++outcome.n_steps;
        record(outcome.n_steps);
        outcome.reached = std::any_cast<bool>(step.info().at("reached"));
        outcome.crashed = std::any_cast<bool>(step.info().at("crashed"));
    }
    return outcome;
}

template <typename A> void evaluate(const A &agent, RecurrentActorCritic &model)
{
    uint_t reached = 0;
    real_t steps = 0.0;
    uint_t crashed = 0;
    for (uint_t i = 0; i < N_TESTS; ++i)
    {
        std::ofstream csv;
        if (i == 0)
        {
            csv.open(agent.csv);
        }
        const auto outcome = test(agent, model, 1000000 + i, i == 0 ? &csv : nullptr);
        crashed += outcome.crashed ? 1 : 0;
        if (outcome.reached)
        {
            ++reached;
            steps += outcome.n_steps;
        }
    }
    std::printf("   %-51s %9lu of %lu %12.1f %10lu\n", agent.name.c_str(), reached, N_TESTS,
                reached ? steps / reached : 0.0, crashed);
    std::fflush(stdout);
}

// The warehouse for the GIF: the floor, then the obstacles, a box a row, and the goal
void write_map()
{
    const auto env = made();
    const auto &world = env.world();
    std::ofstream map("warehouse_map.csv");
    map << "kind,x0,y0,x1,y1\n";
    map << "floor,0,0," << world.width() << "," << world.height() << "\n";
    for (const auto &b : world.obstacles())
    {
        map << "box," << b.x0 << "," << b.y0 << "," << b.x1 << "," << b.y1 << "\n";
    }
    map << "goal," << world.goal()[0] << "," << world.goal()[1] << ","
        << ChronoWarehouse::GOAL_RADIUS << ",0\n";
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_iterations = 1000;
    uint_t seed = 7;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string a = argv[i];
        if (a == "--iterations")
        {
            n_iterations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (a == "--seed")
        {
            seed = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (a == "--tests")
        {
            N_TESTS = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    // on networks this small libtorch's own threads only cost; and every reset loads a lidar,
    // which bitsim would announce
    torch::set_num_threads(1);
    bitsim::log::set_level("bitsim", bitsim::log::Level::warn);

    const Agent told{"feed-forward, told its pose",
                     []
                     {
                         TruePose e;
                         e.make("v1", {}, {});
                         return e;
                     },
                     MemoryCell::NONE, "told.csv"};
    const Agent beams{"feed-forward, the beams and the odometry", made, MemoryCell::NONE,
                      "beams.csv"};
    const Agent gru{"GRU, the beams and the odometry", made, MemoryCell::GRU, "gru.csv"};

    write_map();
    std::printf("1. Training: %lu iterations of %lu steps in each of %lu robots\n", n_iterations,
                ppo_config().n_steps, N_ENVS);
    const auto start = std::chrono::steady_clock::now();
    auto m_told = train(told, n_iterations, seed);
    auto m_beams = train(beams, n_iterations, seed);
    auto m_gru = train(gru, n_iterations, seed);
    std::printf("   in %.1f s\n\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());

    std::printf("2. From %lu starts they never trained on\n", N_TESTS);
    std::printf("   agent                                               reached the goal   mean "
                "steps     crashed\n");
    evaluate(told, m_told);
    evaluate(beams, m_beams);
    evaluate(gru, m_gru);
    // the policy that was told its pose, now given the filter's estimate of it
    for (const uint_t n : {uint_t{1000}, uint_t{3000}})
    {
        N_PARTICLES = n;
        const Agent filtered{"told its pose in training, then a filter of " + std::to_string(n),
                             []
                             {
                                 Believed e;
                                 e.make("v1", {}, {});
                                 return e;
                             },
                             MemoryCell::NONE, "filter_" + std::to_string(n) + ".csv"};
        evaluate(filtered, m_told);
    }
    std::printf(
        "   the first start of each is in told.csv, beams.csv, gru.csv and filter_<n>.csv,\n"
        "   the warehouse in warehouse_map.csv\n");
    return 0;
}

#else
#include <iostream>
int main()
{
    std::cerr << "This example needs bitsim built with Project Chrono" << std::endl;
    return 1;
}
#endif
