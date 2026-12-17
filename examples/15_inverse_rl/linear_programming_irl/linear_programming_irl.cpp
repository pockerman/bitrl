// Linear programming IRL (Ng and Russell, 2000): the reward under which the expert's policy beats
// every other action by the widest margin, found by linear programming.
//
// 1. The expert of expert_demonstrations, its whole policy, and the rewards that explain it with
//    no penalty: a reward a cell.
// 2. The L1 penalty: how the reward thins out as it grows, the value at which it becomes zero
//    everywhere, and the reward just below that value, the one Ng and Russell take.
// 3. Whether these rewards explain the expert: the states where its action is the only best one,
//    and the EVD of the best policy of each, on the expert's own grid.
// 4. A reward made of the grid's four features: the weights, and the EVD of their best policy on
//    the expert's grid and on a grid it never saw.
//
// Writes expert_new_grid.csv, lp_new_grid.csv and feature_grid_new_grid.txt, which
// examples/tools/feature_grid_gif.py draws.
//
// Usage: linear_programming_irl [--bisections 12]

#include "bitrl/rl/irl/linear_programming_irl.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"

#include <any>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace
{

using bitrl::DynMat;
using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::maths::optim::LinearProgramStatus;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::LinearProgrammingIRL;
using bitrl::rl::irl::LinearProgrammingIRLConfig;
using bitrl::rl::irl::LinearProgrammingIRLResult;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::record_demonstrations;

typedef FeatureGridWorld<8, 10> Grid;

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

// the grid of max_entropy_irl that the expert never saw
const std::vector<std::string> NEW_GRID = {
    "S...wwww.G", //
    "ggg.wwww..", //
    "ggg......g", //
    "...gggg.gg", //
    ".w.gggg.gg", //
    ".w......ww", //
    ".wwwgggg..", //
    "S.......g.", //
};

const real_t GAMMA = 0.95;

// a reward smaller than this, against the bound of 1, counts as zero: the simplex method leaves
// rounding errors of about 1e-8
const real_t ZERO = 1.0e-6;

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

std::vector<uint_t> greedy_actions(const DynMat<real_t> &policy)
{
    std::vector<uint_t> actions(policy.rows());
    for (Eigen::Index s = 0; s < policy.rows(); ++s)
    {
        Eigen::Index best;
        policy.row(s).maxCoeff(&best);
        actions[s] = static_cast<uint_t>(best);
    }
    return actions;
}

// how much of the true reward the best policy of `rewards` loses, against the best policy
real_t evd(const Grid &env, const DynVec<real_t> &rewards)
{
    const auto policy = optimal_policy(env, rewards, GAMMA);
    return expected_value_difference(env, env.rewards(), policy, env.start_distribution(), GAMMA,
                                     env.max_steps());
}

uint_t nonzero(const DynVec<real_t> &rewards)
{
    uint_t count = 0;
    for (Eigen::Index s = 0; s < rewards.size(); ++s)
    {
        count += std::abs(rewards[s]) > ZERO ? 1 : 0;
    }
    return count;
}

// the states where the expert's action is the only best one under `rewards`, by more than `gap`,
// of those where the episode goes on
uint_t strictly_explained(const Grid &env, const std::vector<uint_t> &expert,
                          const DynVec<real_t> &rewards, real_t gap = 1.0e-9)
{
    const auto q = LinearProgrammingIRL::action_value_matrices(env, expert, GAMMA);
    uint_t count = 0;
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        if (env.is_terminal(s))
        {
            continue;
        }
        bool strict = true;
        for (uint_t a = 0; a < env.n_actions() && strict; ++a)
        {
            if (a != expert[s])
            {
                strict = q[expert[s]].row(s).dot(rewards) - q[a].row(s).dot(rewards) > gap;
            }
        }
        count += strict ? 1 : 0;
    }
    return count;
}

void print_map(const Grid &env, const DynVec<real_t> &rewards)
{
    for (uint_t r = 0; r < Grid::N_ROWS; ++r)
    {
        std::printf("   ");
        for (uint_t c = 0; c < Grid::N_COLS; ++c)
        {
            const real_t value = rewards[Grid::state(r, c)];
            if (std::abs(value) <= ZERO)
            {
                std::printf("     0");
            }
            else
            {
                std::printf(" %+5.2f", value);
            }
        }
        std::printf("      %s\n", env.map()[r].c_str());
    }
}

LinearProgrammingIRLResult fit(const Grid &env, const std::vector<uint_t> &expert, real_t l1,
                               double &seconds)
{
    LinearProgrammingIRLConfig config;
    config.gamma = GAMMA;
    config.l1 = l1;
    const auto start = std::chrono::steady_clock::now();
    auto result = LinearProgrammingIRL(config).fit(env, expert);
    seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (result.status != LinearProgramStatus::OPTIMAL)
    {
        std::printf("   the simplex method did not finish (status %d)\n",
                    static_cast<int>(result.status));
        std::exit(1);
    }
    return result;
}

void record(Grid env, const DynVec<real_t> &rewards, const std::string &file)
{
    const auto actions = greedy_actions(optimal_policy(env, rewards, GAMMA));
    record_demonstrations(
        env, [&actions](uint_t s) { return actions[s]; }, 20, 100000)
        .save_csv(file);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t bisections = 12;
    // --quick 1 skips the penalty (2 and 3), which solves the program about fifteen times
    bool quick = false;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--bisections")
        {
            bisections = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--quick")
        {
            quick = std::strtoul(argv[i + 1], nullptr, 10) != 0;
        }
    }

    const auto env = make_grid(MAP);
    const auto new_grid = make_grid(NEW_GRID);

    // the expert: the best policy of the true reward, in every cell
    const auto expert = greedy_actions(optimal_policy(env, env.rewards(), GAMMA));
    const auto n_open = env.n_states() - 1;

    std::printf("1. The rewards that explain the expert's policy, a reward a cell, |R| <= 1, "
                "no penalty\n");
    double seconds = 0.0;
    const auto plain = fit(env, expert, 0.0, seconds);
    std::printf("   the simplex method: %lu pivots, %.1f s; summed margin %.4f over the %lu "
                "cells where the episode goes on\n",
                plain.iterations, seconds, plain.margin, n_open);
    print_map(env, plain.rewards);
    std::printf("   the true reward, for comparison\n");
    print_map(env, env.rewards());

    if (quick)
    {
        std::printf("\n   --quick: the penalty, 2 and 3, skipped\n");
    }
    else
    {
        std::printf("\n2. The L1 penalty\n");
        std::printf("   %8s %10s %12s %14s %12s\n", "lambda", "nonzero", "margin", "explained",
                    "EVD");
        std::vector<real_t> lambdas = {0.0, 0.05, 0.2, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0};
        for (const auto l1 : lambdas)
        {
            const auto r = fit(env, expert, l1, seconds);
            std::printf("   %8.2f %10lu %12.4f %10lu/%lu %12.4f\n", l1, nonzero(r.rewards),
                        r.margin + 0.0, strictly_explained(env, expert, r.rewards), n_open,
                        evd(env, r.rewards));
        }

        std::printf("\n   the reward at lambda = 1\n");
        print_map(env, fit(env, expert, 1.0, seconds).rewards);

        // the smallest penalty at which the reward is zero everywhere, by bisection
        real_t low = 0.0;
        real_t high = 1.0;
        while (nonzero(fit(env, expert, high, seconds).rewards) > 0)
        {
            low = high;
            high *= 2.0;
        }
        for (uint_t k = 0; k < bisections; ++k)
        {
            const real_t mid = 0.5 * (low + high);
            (nonzero(fit(env, expert, mid, seconds).rewards) > 0 ? low : high) = mid;
        }
        std::printf(
            "\n   the reward is zero everywhere from lambda = %.4f (between %.4f and %.4f)\n", high,
            low, high);
        const real_t chosen = 0.9 * low;
        const auto simple = fit(env, expert, chosen, seconds);
        std::printf("   just below it, at lambda = %.4f: %lu nonzero rewards, margin %.4f, "
                    "%lu/%lu cells explained, EVD %.4f\n",
                    chosen, nonzero(simple.rewards), simple.margin,
                    strictly_explained(env, expert, simple.rewards), n_open,
                    evd(env, simple.rewards));
        print_map(env, simple.rewards);

        std::printf("\n3. What the rewards explain, on the expert's grid\n");
        std::printf("   %-28s %14s %12s\n", "", "explained", "EVD");
        std::printf("   %-28s %10lu/%lu %12.4f\n", "the true reward",
                    strictly_explained(env, expert, env.rewards()), n_open,
                    evd(env, env.rewards()));
        std::printf("   %-28s %10lu/%lu %12.4f\n", "no penalty",
                    strictly_explained(env, expert, plain.rewards), n_open,
                    evd(env, plain.rewards));
        std::printf("   %-28s %10lu/%lu %12.4f\n", "just below the zero reward",
                    strictly_explained(env, expert, simple.rewards), n_open,
                    evd(env, simple.rewards));
        DynVec<real_t> goal_only = DynVec<real_t>::Zero(env.n_states());
        goal_only[env.n_states() - 1] = 1.0;
        std::printf("   %-28s %10lu/%lu %12.4f\n", "only the goal",
                    strictly_explained(env, expert, goal_only), n_open, evd(env, goal_only));
    }

    std::printf("\n4. A reward made of the four features, |w| <= 1\n");
    LinearProgrammingIRLConfig config;
    config.gamma = GAMMA;
    const auto start = std::chrono::steady_clock::now();
    const auto features = LinearProgrammingIRL(config).fit(env, expert, env.features());
    seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (features.status != LinearProgramStatus::OPTIMAL)
    {
        std::printf("   the simplex method did not finish\n");
        return 1;
    }
    std::printf("   the simplex method: %lu pivots, %.2f s; summed penalised margin %.4f\n",
                features.iterations, seconds, features.margin);
    std::printf("   %-28s   road  grass  water   goal\n", "");
    const auto print_weights = [](const char *name, const DynVec<real_t> &w)
    {
        std::printf("   %-28s", name);
        const real_t top = w.cwiseAbs().maxCoeff();
        for (Eigen::Index k = 0; k < w.size(); ++k)
        {
            std::printf(" %+6.2f", w[k] / top);
        }
        std::printf("\n");
    };
    print_weights("the true weights", env.weights());
    print_weights("linear programming", features.weights);
    std::printf("   (each divided by its largest)\n");
    const DynVec<real_t> new_rewards =
        (new_grid.features() * features.weights.transpose()).transpose();
    std::printf("   %-28s %14s %12s %12s\n", "", "explained", "EVD", "EVD, new grid");
    std::printf("   %-28s %10lu/%lu %12.4f %12.4f\n", "the true reward",
                strictly_explained(env, expert, env.rewards()), n_open, evd(env, env.rewards()),
                evd(new_grid, new_grid.rewards()));
    std::printf("   %-28s %10lu/%lu %12.4f %12.4f\n", "linear programming",
                strictly_explained(env, expert, features.rewards), n_open,
                evd(env, features.rewards), evd(new_grid, new_rewards));

    // episodes on the new grid, for the GIF
    record(new_grid, new_grid.rewards(), "expert_new_grid.csv");
    record(new_grid, new_rewards, "lp_new_grid.csv");
    std::ofstream map_file("feature_grid_new_grid.txt");
    for (const auto &row : new_grid.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote expert_new_grid.csv, lp_new_grid.csv and feature_grid_new_grid.txt\n");
    return 0;
}
