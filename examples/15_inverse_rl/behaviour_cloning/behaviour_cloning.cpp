// Behaviour cloning: copy the expert's actions, with no reward, and see where that breaks.
//
// 1. The grid of expert_demonstrations: a tabular cloner from 1 to 100 demonstrations, tested
//    from the expert's starts and from starts the expert never used.
// 2. CartPole: a network cloned from a scripted expert, from 1 to 20 demonstrations, and DAgger,
//    which asks the expert about the states the clone reaches.
//
// Writes clone_3.csv, clone_100_new_starts.csv, expert_new_starts.csv, feature_grid_map.txt and
// feature_grid_new_starts.txt, which examples/tools/feature_grid_gif.py draws.
//
// Usage: behaviour_cloning [--tests 500] [--epochs 100]

#include "bitrl/rl/irl/behaviour_cloning.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/algorithms/dp/value_iteration.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/neural_behaviour_cloning.h"

#include <torch/torch.h>

#include <any>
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
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::algos::dp::ValueIteration;
using bitrl::rl::algos::dp::ValueIterationConfig;
using bitrl::rl::irl::BehaviourCloning;
using bitrl::rl::irl::BehaviourCloningConfig;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::record_expert_labels;
using bitrl::rl::irl::TabularBehaviourCloning;

typedef FeatureGridWorld<8, 10> Grid;
typedef std::vector<real_t> PoleState;

// the grid of expert_demonstrations
const std::vector<std::string> MAP = {
    "S.....gggg", //
    ".gggg.gggg", //
    ".gwwg.....", //
    ".gwwg.www.", //
    ".gggg.www.", //
    "......ggg.", //
    "ggggwwwg..", //
    "S..g....gG", //
};

// the same grid, with starts the expert never used: the middle of the left side and the top right
const std::vector<std::string> NEW_STARTS = {
    "......gggS", //
    ".gggg.gggg", //
    ".gwwg.....", //
    "Sgwwg.www.", //
    ".gggg.www.", //
    "......ggg.", //
    "ggggwwwg..", //
    "...g....gG", //
};

const uint_t TEST_SEED = 100000;

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

std::vector<uint_t> solve(Grid &env)
{
    ValueIterationConfig config;
    config.gamma = 0.95;
    config.tolerance = 1.0e-10;
    ValueIteration<Grid> solver(config);
    solver.actions_before_training_begins(env);
    for (uint_t sweep = 0; sweep < 10000; ++sweep)
    {
        if (solver.on_training_episode(env, sweep).stop_training)
        {
            break;
        }
    }
    const auto policy = solver.build_policy(env);
    std::vector<uint_t> actions(env.n_states());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        actions[s] = policy.on_state(s);
    }
    return actions;
}

struct GridScore
{
    real_t reached{0.0};
    real_t mean_return{0.0};
    real_t steps{0.0};
    real_t unseen{0.0}; // the share of the steps taken in states the expert never visited
};

template <typename Policy>
GridScore score_grid(Grid &env, Policy &&policy, const TabularBehaviourCloning *clone, uint_t n,
                     Demonstrations<uint_t, uint_t> *keep = nullptr)
{
    GridScore score;
    const auto episodes = record_demonstrations(env, policy, n, TEST_SEED);
    real_t unseen = 0.0;
    for (const auto &t : episodes)
    {
        score.reached += env.is_terminal(t.states.back()) ? 1.0 : 0.0;
        score.steps += t.n_steps();
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            unseen += clone != nullptr && !clone->visited(t.states[i]) ? 1.0 : 0.0;
        }
    }
    score.unseen = score.steps > 0.0 ? unseen / score.steps : 0.0;
    score.reached /= n;
    score.steps /= n;
    score.mean_return = episodes.mean_total_reward();
    if (keep != nullptr)
    {
        *keep = episodes;
    }
    return score;
}

void print_grid_row(const char *name, const GridScore &s)
{
    std::printf("   %-26s %6.0f%%   %+9.3f   %7.1f   %9.0f%%\n", name, 100.0 * s.reached,
                s.mean_return, s.steps, 100.0 * s.unseen);
}

// a scripted expert for CartPole: push the way that brings the pole and the cart back
uint_t pole_expert(const PoleState &s)
{
    return s[2] + 0.5 * s[3] + 0.05 * s[0] + 0.2 * s[1] > 0.0 ? 1 : 0;
}

// the share of the actions replaced by a random push in the tests
real_t PUSHES = 0.25;

// the mean length of n test episodes, in which a share PUSHES of the actions is replaced by a
// random one, the same pushes for every policy
real_t mean_length(CartPole &env, const std::function<uint_t(const PoleState &)> &policy, uint_t n)
{
    std::mt19937_64 rng(11);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    const auto pushed = [&](const PoleState &s) -> uint_t
    {
        const auto u = uniform(rng);
        const auto push = uniform(rng) < 0.5 ? 0u : 1u;
        return u < PUSHES ? push : policy(s);
    };
    const auto episodes = record_demonstrations(env, pushed, n, TEST_SEED);
    return static_cast<real_t>(episodes.n_steps()) / n;
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_tests = 500;
    uint_t epochs = 100;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--tests")
        {
            n_tests = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--epochs")
        {
            epochs = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    torch::set_num_threads(1);

    // ---------------------------------------------------------------- the grid
    auto env = make_grid(MAP);
    auto new_starts = make_grid(NEW_STARTS);
    const auto expert = solve(env);
    auto expert_policy = [&expert](uint_t s) { return expert[s]; };

    std::printf("1. The grid of expert_demonstrations: a tabular clone of the expert\n");
    std::printf("   %lu test episodes from the expert's starts\n", n_tests);
    std::printf("   %-26s %7s   %9s   %7s   %10s\n", "policy", "goal", "return", "steps", "unseen");
    print_grid_row("the expert", score_grid(env, expert_policy, nullptr, n_tests));

    std::mt19937_64 rng(5);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    TabularBehaviourCloning clone(env.n_states(), env.n_actions());
    auto clone_policy = [&clone, &rng, &uniform](uint_t s)
    { return clone.sample(s, uniform(rng)); };
    for (const uint_t n : {1u, 3u, 10u, 30u, 100u})
    {
        clone.fit(record_demonstrations(env, expert_policy, n));
        uint_t visited = 0;
        for (uint_t s = 0; s < env.n_states(); ++s)
        {
            visited += clone.visited(s) ? 1 : 0;
        }
        Demonstrations<uint_t, uint_t> kept;
        const auto score = score_grid(env, clone_policy, &clone, n_tests, &kept);
        if (n == 3)
        {
            kept.save_csv("clone_3.csv");
        }
        const auto name =
            "clone of " + std::to_string(n) + " (" + std::to_string(visited) + " cells)";
        print_grid_row(name.c_str(), score);
    }
    std::printf("   unseen: the share of the steps taken in cells the expert never acted in\n\n");

    std::printf("   the same, from starts the expert never used (the clone of 100)\n");
    Demonstrations<uint_t, uint_t> expert_new, clone_new;
    print_grid_row("the expert",
                   score_grid(new_starts, expert_policy, nullptr, n_tests, &expert_new));
    print_grid_row("clone of 100",
                   score_grid(new_starts, clone_policy, &clone, n_tests, &clone_new));
    expert_new.save_csv("expert_new_starts.csv");
    clone_new.save_csv("clone_100_new_starts.csv");
    std::printf("\n");

    // ---------------------------------------------------------------- CartPole
    CartPole pole;
    pole.make("v1", {}, {});
    const uint_t pole_tests = std::max<uint_t>(1, n_tests / 5);

    std::printf("2. CartPole: a network cloned from a scripted expert\n");
    std::printf("   %lu test episodes of at most 500 steps, %.0f%% of the actions replaced by a "
                "random push\n",
                pole_tests, 100.0 * PUSHES);
    std::printf("   %-34s %9s   %12s\n", "policy", "pairs", "mean length");
    std::printf("   %-34s %9s   %12.1f\n", "the expert", "",
                mean_length(pole, pole_expert, pole_tests));

    BehaviourCloningConfig config;
    config.epochs = epochs;
    config.seed = 3;
    BehaviourCloning network(4, 2, config);
    auto network_policy = [&network](const PoleState &s) { return network.action(s); };
    for (const uint_t n : {1u, 5u, 20u})
    {
        const auto demos = record_demonstrations(pole, pole_expert, n);
        network.fit(demos);
        const auto name = "clone of " + std::to_string(n) + " episodes";
        std::printf("   %-34s %9lu   %12.1f\n", name.c_str(), demos.n_steps(),
                    mean_length(pole, network_policy, pole_tests));
    }

    // DAgger: play the clone, ask the expert what it would have done, add that, train again
    std::printf("\n   DAgger, from the clone of 1 episode: each round plays the clone for 2 "
                "episodes\n   and adds the expert's actions in the states it reached\n");
    auto data = record_demonstrations(pole, pole_expert, 1);
    network.fit(data);
    for (uint_t round = 1; round <= 4; ++round)
    {
        const auto labelled =
            record_expert_labels(pole, network_policy, pole_expert, 2, 1000 + 10 * round);
        for (const auto &t : labelled)
        {
            data.add(t);
        }
        network.fit(data);
        const auto name = "after round " + std::to_string(round);
        std::printf("   %-34s %9lu   %12.1f\n", name.c_str(), data.n_steps(),
                    mean_length(pole, network_policy, pole_tests));
    }

    std::ofstream map_file("feature_grid_map.txt");
    for (const auto &row : env.map())
    {
        map_file << row << "\n";
    }
    std::ofstream new_starts_file("feature_grid_new_starts.txt");
    for (const auto &row : new_starts.map())
    {
        new_starts_file << row << "\n";
    }
    std::printf("\n   wrote clone_3.csv, expert_new_starts.csv, clone_100_new_starts.csv,\n"
                "   feature_grid_map.txt and feature_grid_new_starts.txt\n");
    return 0;
}
