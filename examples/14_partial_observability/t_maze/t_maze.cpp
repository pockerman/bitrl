// The T-maze: the sign at the start of a corridor says whether the goal is north or south of
// the junction at its end, and nothing in the corridor says it again. Evolution strategies learn
// a policy that sees the last k observations, for three k. A policy whose window does not reach
// back to the sign from the junction can only guess.
#include "bitrl/envs/pomdp/t_maze.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_history.h"
#include "bitrl/envs/pomdp/one_hot_observation.h"
#include "bitrl/rl/algorithms/es/evolution_strategy.h"
#include "bitrl/rl/policies/mlp_policy.h"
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
using bitrl::envs::pomdp::ObservationHistory;
using bitrl::envs::pomdp::OneHotObservation;
using bitrl::envs::pomdp::TMaze;
using namespace bitrl::rl::algos::es;
using bitrl::rl::policies::MLPPolicy;

const uint_t LENGTH = 10;    // the steps from the sign to the junction
const uint_t MAX_STEPS = 30; // an episode is cut short after them
const char *ACTIONS[] = {"north", "east", "south", "west"};

// the agent sees the last k observations, each one-hot, oldest first
typedef ObservationHistory<OneHotObservation<TMaze>> Window;

Window window(uint_t k)
{
    Window env(OneHotObservation<TMaze>(TMaze()), k);
    env.make("v0", {{"length", LENGTH}, {"max_steps", MAX_STEPS}}, {});
    return env;
}

// The maze is the same in every episode but for where the goal is, so two episodes, one for
// each goal, are all there is to learn from and to test: the seeds of the first episode with the
// goal north and of the first with it south
std::vector<uint_t> seeds()
{
    auto env = window(1);
    std::vector<uint_t> found(2, 0);
    std::vector<bool> have(2, false);
    for (uint_t seed = 0; !(have[0] && have[1]); ++seed)
    {
        env.reset(seed);
        const uint_t g = env.env().env().goal_is_north(env.hidden_state()) ? 0 : 1;
        if (!have[g])
        {
            found[g] = seed;
            have[g] = true;
        }
    }
    return found;
}

// the policy: the window -> 16 tanh -> the action with the largest output
MLPPolicy net(uint_t k) { return MLPPolicy({4 * k, 16, 4}); }

ESConfig config()
{
    ESConfig c;
    c.n_pairs = 32;
    c.sigma = 0.3;
    c.learning_rate = 0.05;
    return c;
}

// the fitness of parameters is the return of the two episodes
std::vector<real_t> train(uint_t k, uint_t generations, const std::vector<uint_t> &goal_seeds)
{
    auto &pool = bitsim::utils::concurrency::default_thread_pool();
    const auto policy = net(k);
    auto fitness = [&](const std::vector<real_t> &p, uint_t, uint_t)
    {
        auto env = window(k);
        auto act = [&](const std::vector<real_t> &x) { return policy.act_discrete(p, x); };
        real_t r = 0.0;
        for (const auto seed : goal_seeds)
        {
            r += episode_return(env, act, seed, MAX_STEPS);
        }
        return r;
    };
    EvolutionStrategy es(config(), policy.initial_parameters(1));
    std::printf("   the last %2lu observations: %3lu inputs, %4lu parameters\n", k, 4 * k,
                policy.n_parameters());
    for (uint_t g = 0; g < generations; ++g)
    {
        const auto r = es.step(fitness, pool);
        if (g % 100 == 0 || g + 1 == generations)
        {
            std::printf("      generation %4lu: mean %5.2f, best %5.2f\n", g, r.mean_fitness,
                        r.max_fitness);
        }
    }
    return es.parameters();
}

// the two episodes of a learned policy; each step goes to the CSV, from the hidden state
void test(uint_t k, const std::vector<real_t> &p, const std::vector<uint_t> &goal_seeds,
          std::ofstream &csv)
{
    const auto policy = net(k);
    auto env = window(k);
    std::printf("   the last %2lu observations:", k);
    for (uint_t e = 0; e < goal_seeds.size(); ++e)
    {
        auto step = env.reset(goal_seeds[e]);
        const auto &maze = env.env().env();
        const bool north = maze.goal_is_north(env.hidden_state());
        real_t total = 0.0;
        uint_t t = 0;
        uint_t a = 4; // none yet
        while (true)
        {
            const auto s = env.hidden_state();
            csv << k << "," << e << "," << t << "," << (north ? "north" : "south") << ","
                << maze.position(s) << "," << (a < 4 ? ACTIONS[a] : "") << "," << total << "\n";
            if (step.done())
            {
                break;
            }
            a = policy.act_discrete(p, step.observation());
            step = env.step(a);
            total += step.reward();
            ++t;
        }
        const bool reached = total > 0.0;
        std::printf("   goal %s: %-7s in %2lu steps, return %5.2f%s", north ? "north" : "south",
                    reached ? "reached" : "missed", t, total, e == 0 ? ";" : "\n");
    }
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

    const auto goal_seeds = seeds();
    // the observation now; the last LENGTH, which at the junction no longer hold the sign; and
    // the last LENGTH + 1, which do, if the agent went straight there
    const std::vector<uint_t> windows = {1, LENGTH, LENGTH + 1};

    std::printf("1. Learning the T-maze, a corridor of %lu steps, %lu generations of %lu "
                "pairs of episodes, from\n",
                LENGTH, generations, 2 * config().n_pairs);
    const auto start = std::chrono::steady_clock::now();
    std::vector<std::vector<real_t>> learned;
    for (const auto k : windows)
    {
        learned.push_back(train(k, generations, goal_seeds));
    }
    std::printf("   in %.1f s\n\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());

    std::printf("2. The learned policies, with the goal north and with it south\n");
    std::ofstream csv("t_maze.csv");
    csv << "window,episode,t,goal,position,action,return\n";
    for (uint_t i = 0; i < windows.size(); ++i)
    {
        test(windows[i], learned[i], goal_seeds, csv);
    }
    std::printf("   every step is in t_maze.csv\n");
    return 0;
}
