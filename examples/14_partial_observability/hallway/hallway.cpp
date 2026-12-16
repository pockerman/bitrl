// Planning with a belief. QMDP and point-based value iteration (PBVI) turn the model of a POMDP
// into a policy over beliefs. On the tiger, PBVI finds the optimal value and QMDP happens to
// find the same policy. In the hallway, a maze where the agent sees only the walls around it,
// the two differ: the example compares them with an agent that moves at random and one that
// sees where it is.
#include "bitrl/envs/pomdp/hallway.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/tiger.h"
#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"
#include "bitrl/rl/algorithms/pomdp/pbvi.h"
#include "bitrl/rl/algorithms/pomdp/qmdp.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::DiscretePOMDPModel;
using bitrl::envs::pomdp::Hallway;
using bitrl::envs::pomdp::Tiger;
using namespace bitrl::rl::algos::pomdp;
using bitrl::rl::policies::AlphaVectorPolicy;

typedef std::chrono::steady_clock Clock;

real_t seconds_since(Clock::time_point start)
{
    return std::chrono::duration<real_t>(Clock::now() - start).count();
}

// An agent: given the belief and the hidden state, which only the agent that sees the state
// may use, the action
typedef std::function<uint_t(const DiscreteBelief &, uint_t)> Agent;

struct Result
{
    real_t mean_return{0.0};
    real_t std_error{0.0};
    real_t reached{0.0};    // the share of episodes that end at a terminal state
    real_t mean_steps{0.0}; // the steps of those that do
};

// episodes 0 to n - 1, the agent's belief kept with Bayes' rule; the first goes to the CSV if
// it is given
template <typename Env>
Result evaluate(Env &env, const Agent &agent, uint_t n, std::ofstream *csv = nullptr,
                const std::string &name = "")
{
    const auto &m = env.model();
    Result r;
    real_t sum2 = 0.0;
    uint_t n_reached = 0;
    for (uint_t e = 0; e < n; ++e)
    {
        DiscreteBelief b(m);
        auto step = env.reset(e);
        b.start(step.observation());
        real_t g = 0.0;
        real_t discount = 1.0;
        while (true)
        {
            const auto s = env.hidden_state();
            const auto a = step.done() ? m.n_actions() : agent(b, s);
            if (csv && e == 0)
            {
                *csv << name << "," << env.n_steps() << "," << s << "," << step.observation() << ","
                     << a;
                for (const auto p : b.probabilities())
                {
                    *csv << "," << p;
                }
                *csv << "\n";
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
        if (m.is_terminal(env.hidden_state()))
        {
            ++n_reached;
            r.mean_steps += env.n_steps();
        }
        r.mean_return += g / n;
        sum2 += g * g / n;
    }
    r.std_error = std::sqrt(std::max(0.0, sum2 - r.mean_return * r.mean_return) / n);
    r.reached = static_cast<real_t>(n_reached) / n;
    r.mean_steps = n_reached > 0 ? r.mean_steps / n_reached : 0.0;
    return r;
}

// the expected value of the start of an episode: the value of the belief after the first
// observation, weighed by the probability of that observation
real_t start_value(const DiscretePOMDPModel &m, const AlphaVectorPolicy &policy)
{
    real_t v = 0.0;
    for (uint_t o = 0; o < m.n_observations(); ++o)
    {
        DiscreteBelief b(m);
        real_t p = 0.0;
        try
        {
            p = b.start(o);
        }
        catch (const std::domain_error &)
        {
            continue;
        }
        v += p * policy.value(b.probabilities());
    }
    return v;
}

void tiger(uint_t n)
{
    Tiger env;
    env.make("v0", {}, {});
    const auto &m = env.model();

    auto start = Clock::now();
    const auto q = qmdp(m);
    const real_t t_q = seconds_since(start);
    start = Clock::now();
    const auto p = pbvi(m);
    const real_t t_p = seconds_since(start);

    std::printf("1. The tiger\n");
    std::printf("   QMDP: %lu vectors, in %.3f s; PBVI: %lu vectors from %lu beliefs, in %.3f s\n",
                q.policy.size(), t_q, p.policy.size(), p.beliefs.size(), t_p);
    std::printf("   the value of the uniform belief: QMDP %.2f, PBVI %.2f; the optimum is "
                "19.37\n",
                q.policy.value({0.5, 0.5}), p.policy.value({0.5, 0.5}));
    std::printf("   the action at the belief that the tiger is left:\n");
    std::printf("      belief    QMDP          PBVI\n");
    const char *names[] = {"listen", "open left", "open right"};
    for (const real_t left : {0.5, 0.85, 0.89, 0.91, 0.97})
    {
        std::printf("      %6.2f    %-12s  %-12s\n", left, names[q.policy.action({left, 1 - left})],
                    names[p.policy.action({left, 1 - left})]);
    }
    const auto rq = evaluate(
        env, [&](const DiscreteBelief &b, uint_t) { return q.policy.action(b.probabilities()); },
        n);
    const auto rp = evaluate(
        env, [&](const DiscreteBelief &b, uint_t) { return p.policy.action(b.probabilities()); },
        n);
    std::printf("   mean return of %lu episodes of 100 steps: QMDP %.1f +- %.1f, PBVI %.1f +- "
                "%.1f\n\n",
                n, rq.mean_return, rq.std_error, rp.mean_return, rp.std_error);
}

void hallway(uint_t n, uint_t n_expansions)
{
    Hallway env;
    env.make("v0", {}, {});
    const auto &m = env.model();

    std::printf("2. The hallway\n");
    for (const auto &row : env.map())
    {
        std::printf("      %s\n", row.c_str());
    }
    std::printf("   %lu states, %lu actions, %lu observations; moves succeed %.0f%% of the "
                "time, each wall sensor is wrong %.0f%%\n",
                m.n_states(), m.n_actions(), m.n_observations(), 90.0, 10.0);

    auto start = Clock::now();
    const auto q = qmdp(m);
    const real_t t_q = seconds_since(start);
    PBVIConfig config;
    config.n_expansions = n_expansions;
    start = Clock::now();
    const auto p = pbvi(m, config);
    const real_t t_p = seconds_since(start);
    std::printf("   QMDP: %lu vectors, in %.3f s; PBVI: %lu vectors from %lu beliefs, in %.2f s\n",
                q.policy.size(), t_q, p.policy.size(), p.beliefs.size(), t_p);
    std::printf("   the value of the start: QMDP %.3f, an upper bound; PBVI %.3f, a lower bound\n",
                start_value(m, q.policy), start_value(m, p.policy));
    std::printf("   PBVI's value of the initial belief, before the first observation, round by "
                "round:\n     ");
    for (const auto v : p.initial_values)
    {
        std::printf(" %.3f", v);
    }
    std::printf("\n\n");

    std::mt19937 rng(5);
    const uint_t n_a = m.n_actions();
    const Agent random = [&](const DiscreteBelief &, uint_t) { return uint_t(rng() % 4); };
    const Agent qmdp_agent = [&](const DiscreteBelief &b, uint_t)
    { return q.policy.action(b.probabilities()); };
    const Agent pbvi_agent = [&](const DiscreteBelief &b, uint_t)
    { return p.policy.action(b.probabilities()); };
    // the best action of an agent that sees where it is
    const Agent sees = [&](const DiscreteBelief &, uint_t s)
    {
        uint_t best = 0;
        for (uint_t a = 1; a < n_a; ++a)
        {
            if (q.q[s * n_a + a] > q.q[s * n_a + best])
            {
                best = a;
            }
        }
        return best;
    };

    std::ofstream csv("hallway.csv");
    csv << "agent,t,state,observation,action";
    for (uint_t s = 0; s < m.n_states(); ++s)
    {
        csv << ",b" << s;
    }
    csv << "\n";
    std::printf("3. %lu episodes of at most %lu steps, from the same starts\n", n, env.max_steps());
    std::printf("   agent                      reached the goal   mean steps   mean return\n");
    const struct
    {
        const char *name;
        const char *csv_name;
        const Agent *agent;
    } agents[] = {{"moves at random", "random", &random},
                  {"QMDP", "qmdp", &qmdp_agent},
                  {"PBVI", "pbvi", &pbvi_agent},
                  {"sees where it is", "sees", &sees}};
    for (const auto &a : agents)
    {
        const auto r = evaluate(env, *a.agent, n, &csv, a.csv_name);
        std::printf("   %-26s %14.1f%%   %10.1f   %.3f +- %.3f\n", a.name, 100.0 * r.reached,
                    r.mean_steps, r.mean_return, r.std_error);
    }
    std::printf("   the first episode of each is in hallway.csv\n");
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n = 2000;
    uint_t n_expansions = 5;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string arg = argv[i];
        if (arg == "--episodes")
        {
            n = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (arg == "--expansions")
        {
            n_expansions = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    tiger(n);
    hallway(n, n_expansions);
    return 0;
}
