// The tiger problem: a door hides a tiger, the other a treasure, and listening tells the agent,
// not for sure, which is which. The agent keeps a belief, the probability that the tiger is
// behind the left door, updates it with Bayes' rule from the model of the environment after
// every step, and opens a door when the belief is sure enough. How sure is best?
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"
#include "bitrl/envs/pomdp/tiger.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::pomdp::DiscretePOMDPModel;
using bitrl::envs::pomdp::Tiger;

const char *ACTIONS[] = {"listen", "open left", "open right"};
const char *OBSERVATIONS[] = {"hear left", "hear right", "nothing"};

// Bayes' rule: the belief after taking `a` and seeing `o`, from the belief `b` before.
// b'(s') is proportional to P(o | a, s') * sum over s of P(s' | s, a) b(s).
std::vector<real_t> update(const DiscretePOMDPModel &m, const std::vector<real_t> &b, uint_t a,
                           uint_t o)
{
    std::vector<real_t> next(m.n_states(), 0.0);
    real_t total = 0.0;
    for (uint_t s_next = 0; s_next < m.n_states(); ++s_next)
    {
        real_t predicted = 0.0;
        for (uint_t s = 0; s < m.n_states(); ++s)
        {
            predicted += m.transition(s, a, s_next) * b[s];
        }
        next[s_next] = m.observation(a, s_next, o) * predicted;
        total += next[s_next];
    }
    for (auto &p : next)
    {
        p /= total;
    }
    return next;
}

// the belief after seeing what it saw first
std::vector<real_t> first_belief(const DiscretePOMDPModel &m, uint_t o)
{
    std::vector<real_t> b = m.initial_belief();
    real_t total = 0.0;
    for (uint_t s = 0; s < m.n_states(); ++s)
    {
        b[s] *= m.initial_observation(s, o);
        total += b[s];
    }
    for (auto &p : b)
    {
        p /= total;
    }
    return b;
}

// open the door the tiger is less likely behind once the belief is at least `sure`; listen
// until then. A `sure` above 1 never opens a door.
uint_t act(const std::vector<real_t> &b, real_t sure)
{
    if (b[Tiger::TIGER_LEFT] >= sure)
    {
        return Tiger::OPEN_RIGHT;
    }
    if (b[Tiger::TIGER_RIGHT] >= sure)
    {
        return Tiger::OPEN_LEFT;
    }
    return Tiger::LISTEN;
}

struct Result
{
    real_t mean_return{0.0};
    real_t std_error{0.0};
    real_t doors{0.0};  // doors opened in an episode
    real_t tigers{0.0}; // of them, the tiger's
};

// the discounted return of episodes 0 to n - 1; the first one goes to `csv`, if it is given
Result evaluate(real_t sure, uint_t n, const char *csv = nullptr)
{
    Tiger env;
    env.make("v0", {}, {});
    const auto &m = env.model();
    std::ofstream out;
    if (csv)
    {
        out.open(csv);
        out << "t,tiger,belief_left,action,observation,reward\n";
    }

    Result r;
    real_t sum2 = 0.0;
    for (uint_t e = 0; e < n; ++e)
    {
        auto step = env.reset(e);
        auto b = first_belief(m, step.observation());
        real_t g = 0.0;
        real_t discount = 1.0;
        uint_t t = 0;
        while (!step.last())
        {
            const auto tiger = env.hidden_state();
            const auto a = act(b, sure);
            step = env.step(a);
            if (a != Tiger::LISTEN)
            {
                r.doors += 1.0 / n;
                r.tigers += step.reward() == Tiger::TIGER_REWARD ? 1.0 / n : 0.0;
            }
            if (csv && e == 0)
            {
                out << t << "," << tiger << "," << b[Tiger::TIGER_LEFT] << "," << a << ","
                    << step.observation() << "," << step.reward() << "\n";
            }
            g += discount * step.reward();
            discount *= m.discount();
            b = update(m, b, a, step.observation());
            ++t;
        }
        r.mean_return += g / n;
        sum2 += g * g / n;
    }
    r.std_error = std::sqrt((sum2 - r.mean_return * r.mean_return) / n);
    return r;
}

// open the door of the treasure every step: the agent that sees where the tiger is
real_t oracle(uint_t n)
{
    Tiger env;
    env.make("v0", {}, {});
    real_t mean = 0.0;
    for (uint_t e = 0; e < n; ++e)
    {
        auto step = env.reset(e);
        real_t g = 0.0;
        real_t discount = 1.0;
        while (!step.last())
        {
            step = env.step(env.hidden_state() == Tiger::TIGER_LEFT ? Tiger::OPEN_RIGHT
                                                                     : Tiger::OPEN_LEFT);
            g += discount * step.reward();
            discount *= env.model().discount();
        }
        mean += g / n;
    }
    return mean;
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n = 2000;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        if (std::string(argv[i]) == "--episodes")
        {
            n = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }

    Tiger env;
    env.make("v0", {}, {});
    const auto &m = env.model();

    std::printf("1. The model\n");
    std::printf("   listening costs %.0f, the treasure gives %.0f, the tiger costs %.0f\n",
                -Tiger::LISTEN_REWARD, Tiger::TREASURE_REWARD, -Tiger::TIGER_REWARD);
    std::printf("   P(hear left | tiger left) = %.2f, P(hear left | tiger right) = %.2f\n",
                m.observation(Tiger::LISTEN, Tiger::TIGER_LEFT, Tiger::HEAR_LEFT),
                m.observation(Tiger::LISTEN, Tiger::TIGER_RIGHT, Tiger::HEAR_LEFT));
    std::printf("   discount %.2f, episodes of %lu steps\n\n", m.discount(), env.max_steps());

    std::printf("2. The belief that the tiger is left, after hearing it left k more times than "
                "right\n");
    auto b = first_belief(m, Tiger::NOTHING);
    std::printf("   k = 0: %.4f\n", b[Tiger::TIGER_LEFT]);
    for (uint_t k = 1; k <= 4; ++k)
    {
        b = update(m, b, Tiger::LISTEN, Tiger::HEAR_LEFT);
        std::printf("   k = %lu: %.4f\n", k, b[Tiger::TIGER_LEFT]);
    }
    std::printf("\n");

    std::printf("3. Open a door when the belief is at least ..., %lu episodes\n", n);
    std::printf("   sure at least   listens first   mean return     doors   the tiger's\n");
    struct Row
    {
        real_t sure;
        const char *name;
        const char *listens;
    };
    const Row rows[] = {{0.5, "0.5", "0"},         {0.8, "0.8", "1 more"},
                        {0.95, "0.95", "2 more"},  {0.99, "0.99", "3 more"},
                        {0.999, "0.999", "4 more"}, {2.0, "never", "for ever"}};
    for (const auto &row : rows)
    {
        const auto r = evaluate(row.sure, n, row.sure == 0.95 ? "tiger.csv" : nullptr);
        std::printf("   %13s   %13s   %6.1f +- %4.1f   %5.1f   %5.1f%%\n", row.name,
                    row.listens, r.mean_return, r.std_error, r.doors,
                    r.doors > 0.0 ? 100.0 * r.tigers / r.doors : 0.0);
    }
    std::printf("   seeing the tiger:                %6.1f\n", oracle(n));
    std::printf("   the first episode at 0.95 is in tiger.csv\n\n");

    std::printf("4. The first steps of it\n");
    std::ifstream csv("tiger.csv");
    std::string line;
    std::getline(csv, line);
    for (uint_t i = 0; i < 12 && std::getline(csv, line); ++i)
    {
        uint_t t, tiger, a, o;
        real_t belief, reward;
        std::sscanf(line.c_str(), "%lu,%lu,%lf,%lu,%lu,%lf", &t, &tiger, &belief, &a, &o,
                    &reward);
        std::printf("   t = %2lu  tiger %-5s  belief left %.3f  %-10s  %-10s  %+5.0f\n", t,
                    tiger == Tiger::TIGER_LEFT ? "left" : "right", belief, ACTIONS[a],
                    OBSERVATIONS[o], reward);
    }
    return 0;
}
