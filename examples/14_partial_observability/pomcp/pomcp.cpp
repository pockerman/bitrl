// Planning by simulation. POMCP, partially observable Monte Carlo planning, needs no model of
// the process, only a simulator of it. It keeps its belief as particles, states the process may
// be in, and searches a tree of histories from them at every step. The example runs it on the
// tiger and on the hallway, with different rollout policies and exploration, and compares it
// with point-based value iteration (PBVI), which plans with the model.
#include "bitrl/rl/algorithms/pomdp/pomcp.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/hallway.h"
#include "bitrl/envs/pomdp/tiger.h"
#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"
#include "bitrl/rl/algorithms/pomdp/pbvi.h"
#include "bitrl/rl/algorithms/pomdp/qmdp.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::Hallway;
using bitrl::envs::pomdp::Tiger;
using namespace bitrl::rl::algos::pomdp;
using bitrl::rl::policies::AlphaVectorPolicy;

typedef std::chrono::steady_clock Clock;

real_t seconds_since(Clock::time_point start)
{
    return std::chrono::duration<real_t>(Clock::now() - start).count();
}

struct Result
{
    real_t mean_return{0.0};
    real_t std_error{0.0};
    real_t reached{0.0};    // the share of episodes that end at a terminal state
    real_t mean_steps{0.0}; // the steps of those that do
    real_t seconds{0.0};
};

// Keeps the statistics of the episodes
struct Stats
{
    uint_t n{0};
    real_t sum{0.0};
    real_t sum2{0.0};
    uint_t n_reached{0};
    real_t steps{0.0};

    void add(real_t g, bool reached, uint_t n_steps)
    {
        ++n;
        sum += g;
        sum2 += g * g;
        if (reached)
        {
            ++n_reached;
            steps += n_steps;
        }
    }

    Result result(Clock::time_point start) const
    {
        Result r;
        r.mean_return = sum / n;
        r.std_error = std::sqrt(std::max(0.0, sum2 / n - r.mean_return * r.mean_return) / n);
        r.reached = static_cast<real_t>(n_reached) / n;
        r.mean_steps = n_reached > 0 ? steps / n_reached : 0.0;
        r.seconds = seconds_since(start);
        return r;
    }
};

// writes a step of the first episode to the CSV: the belief, a probability per state
void write_step(std::ofstream *csv, const std::string &name, uint_t t, uint_t s, uint_t o, uint_t a,
                const std::vector<real_t> &belief)
{
    if (!csv)
    {
        return;
    }
    *csv << name << "," << t << "," << s << "," << o << "," << a;
    for (const auto p : belief)
    {
        *csv << "," << p;
    }
    *csv << "\n";
}

// A policy of alpha vectors, PBVI's or QMDP's, with the belief kept with Bayes' rule from the model
template <typename Env>
Result run_pbvi(Env &env, const AlphaVectorPolicy &policy, uint_t n, std::ofstream *csv = nullptr)
{
    const auto start = Clock::now();
    const auto &m = env.model();
    Stats stats;
    for (uint_t e = 0; e < n; ++e)
    {
        DiscreteBelief b(m);
        auto step = env.reset(e);
        b.start(step.observation());
        real_t g = 0.0;
        real_t discount = 1.0;
        while (true)
        {
            const auto a = step.done() ? m.n_actions() : policy.action(b.probabilities());
            if (e == 0)
            {
                write_step(csv, "pbvi", env.n_steps(), env.hidden_state(), step.observation(), a,
                           b.probabilities());
            }
            if (step.done())
            {
                break;
            }
            step = env.step(a);
            b.update(a, step.observation());
            g += discount * step.reward();
            discount *= m.discount();
        }
        stats.add(g, m.is_terminal(env.hidden_state()), env.n_steps());
    }
    return stats.result(start);
}

// POMCP, with its particles as the belief; the environment is the simulator too
template <typename Env, typename Rollout>
Result run_pomcp(Env &env, POMCPConfig config, Rollout rollout, uint_t n,
                 std::ofstream *csv = nullptr, const std::string &name = "")
{
    const auto start = Clock::now();
    const auto &m = env.model();
    Stats stats;
    const auto seed = config.seed;
    for (uint_t e = 0; e < n; ++e)
    {
        config.seed = seed + e;
        POMCP<Env, Rollout> pomcp(config, rollout);
        auto step = env.reset(e);
        pomcp.start(env, step.observation());
        real_t g = 0.0;
        real_t discount = 1.0;
        while (true)
        {
            const auto a = step.done() ? m.n_actions() : pomcp.plan();
            if (e == 0 && csv)
            {
                std::vector<real_t> belief(m.n_states(), 0.0);
                if (!step.done())
                {
                    for (const auto s : pomcp.particles())
                    {
                        belief[s] += 1.0 / pomcp.particles().size();
                    }
                }
                write_step(csv, name, env.n_steps(), env.hidden_state(), step.observation(), a,
                           belief);
            }
            if (step.done())
            {
                break;
            }
            step = env.step(a);
            g += discount * step.reward();
            discount *= m.discount();
            if (!step.done())
            {
                pomcp.update(a, step.observation());
            }
        }
        stats.add(g, m.is_terminal(env.hidden_state()), env.n_steps());
    }
    return stats.result(start);
}

// A rollout that always listens: it knows nothing about where the tiger is
struct ListenRollout
{
    template <typename Env> uint_t operator()(const Env &, std::mt19937 &) const
    {
        return Tiger::LISTEN;
    }
};

struct Row
{
    std::string name;
    Result result;
};

void print_tiger(const std::vector<Row> &rows)
{
    std::printf("   agent                                 mean return     time\n");
    for (const auto &r : rows)
    {
        std::printf("   %-34s %7.2f +- %4.2f %6.1f s\n", r.name.c_str(), r.result.mean_return,
                    r.result.std_error, r.result.seconds);
    }
}

void tiger(uint_t n, uint_t n_simulations)
{
    // episodes of 30 steps, short enough for POMCP to run hundreds of them
    Tiger env;
    env.make("v0", {{"max_steps", uint_t(30)}}, {});
    const auto p = pbvi(env.model());
    std::printf("1. The tiger: %lu episodes of %lu steps, POMCP with %lu simulations a step\n", n,
                env.max_steps(), n_simulations);

    POMCPConfig c;
    c.n_simulations = n_simulations;
    c.gamma = env.model().discount();
    c.max_depth = 30;
    // the returns of the tiger go from -100 to 10
    c.exploration = 110.0;
    std::vector<Row> rows;
    rows.push_back({"PBVI, with the model", run_pbvi(env, p.policy, n)});
    rows.push_back({"POMCP, random rollout",
                    run_pomcp(env, c, bitrl::rl::algos::mc::UniformRolloutPolicy(), n)});
    rows.push_back({"POMCP, listening rollout", run_pomcp(env, c, ListenRollout(), n)});
    print_tiger(rows);
    std::printf("\n");
}

void hallway(uint_t n, uint_t n_simulations)
{
    Hallway env;
    env.make("v0", {}, {});
    const auto p = pbvi(env.model());
    const auto q = qmdp(env.model());
    std::printf("2. The hallway: %lu episodes of at most %lu steps\n", n, env.max_steps());

    std::ofstream csv("pomcp.csv");
    csv << "agent,t,state,observation,action";
    for (uint_t s = 0; s < env.model().n_states(); ++s)
    {
        csv << ",b" << s;
    }
    csv << "\n";

    std::printf("   agent                            reached the goal   mean steps   mean return"
                "      time\n");
    auto row = [](const std::string &name, const Result &r)
    {
        std::printf("   %-34s %6.1f%%   %10.1f   %.3f +- %.3f %6.1f s\n", name.c_str(),
                    100.0 * r.reached, r.mean_steps, r.mean_return, r.std_error, r.seconds);
    };
    row("QMDP, with the model", run_pbvi(env, q.policy, n));
    row("PBVI, with the model", run_pbvi(env, p.policy, n, &csv));
    POMCPConfig c;
    c.gamma = env.model().discount();
    c.max_depth = 60;
    // the return is at most 1, for reaching the goal
    c.exploration = 1.0;
    for (const uint_t k : {n_simulations / 10, n_simulations / 3, n_simulations})
    {
        c.n_simulations = std::max<uint_t>(k, 1);
        row("POMCP, " + std::to_string(c.n_simulations) + " simulations",
            run_pomcp(env, c, bitrl::rl::algos::mc::UniformRolloutPolicy(), n,
                      k == n_simulations ? &csv : nullptr, "pomcp"));
    }
    std::printf(
        "   the first episode of PBVI and of POMCP, with %lu simulations, is in pomcp.csv\n",
        n_simulations);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n = 100;
    uint_t n_simulations = 1000;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string arg = argv[i];
        if (arg == "--episodes")
        {
            n = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (arg == "--simulations")
        {
            n_simulations = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    tiger(n, n_simulations);
    hallway(n, n_simulations);
    return 0;
}
