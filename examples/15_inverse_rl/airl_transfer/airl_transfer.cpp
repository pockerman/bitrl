// AIRL's reward after the dynamics change (Fu, Luo and Levine, 2018): a reward of the terrain
// recovered in a maze, and planned on in the same maze with its wall moved.
//
// 1. Two mazes with the same terrain: a wall across the middle with a gap on the left, in which the
//    expert shows the way, and the same wall with the gap on the right.
// 2. AIRL, its policy trained exactly by soft value iteration on g in the first maze, its
//    discriminator on the steps of that policy: how well the discriminator tells them apart, and
//    the EVD of the best policy of g.
// 3. What it recovered: g on each terrain, and h against the expert's values.
// 4. After the change: the EVD of the best policy of each reward, planned in each maze, and of the
//    policies taken over as they are; and the same for AIRL from other seeds.
//
// Writes old_policy_shifted.csv, airl_shifted.csv and feature_grid_shifted.txt, which
// examples/tools/feature_grid_gif.py draws.
//
// Usage: airl_transfer [--demonstrations 50] [--iterations 300] [--seeds 3]

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/airl.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"

#include <torch/torch.h>

#include <any>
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

using bitrl::DynMat;
using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::rl::irl::AIRLDiscriminator;
using bitrl::rl::irl::AIRLDiscriminatorConfig;
using bitrl::rl::irl::deterministic_policy;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::MaxEntIRL;
using bitrl::rl::irl::MaxEntIRLConfig;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::policy_value;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::soft_value_iteration;
using bitrl::rl::irl::start_distribution;
using bitrl::rl::irl::Transitions;
using bitrl::rl::irl::uniform_policy;

typedef FeatureGridWorld<8, 10> Grid;
typedef std::vector<real_t> state_vector;

// the maze the expert shows the way in: the gap in the wall is on the left
const std::vector<std::string> MAZE = {
    "S.....gg..", //
    "..ww..gg..", //
    "..ww......", //
    "#.########", //
    "..........", //
    "..gggg.ww.", //
    "..gggg.ww.", //
    ".........G", //
};

// the same terrain, the gap on the right
const std::vector<std::string> SHIFTED = {
    "S.....gg..", //
    "..ww..gg..", //
    "..ww......", //
    "########.#", //
    "..........", //
    "..gggg.ww.", //
    "..gggg.ww.", //
    ".........G", //
};

const real_t GAMMA = 0.95;
const uint_t N_FEATURES = Grid::N_FEATURES;
const uint_t N_INPUTS = N_FEATURES + Grid::N_STATES;
const char *TERRAIN[] = {"road", "grass", "water", "goal"};

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

// what AIRL sees of a cell: its four features, which g reads, and where it is, one-hot, which h
// reads
state_vector input_of(const Grid &env, uint_t s)
{
    state_vector x(N_INPUTS, 0.0);
    for (uint_t k = 0; k < N_FEATURES; ++k)
    {
        x[k] = env.features()(s, k);
    }
    x[N_FEATURES + s] = 1.0;
    return x;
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

// g of every cell of a grid
DynVec<real_t> rewards_of(const Grid &env, const AIRLDiscriminator &d)
{
    DynVec<real_t> r(env.n_states());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        r[s] = d.reward(input_of(env, s));
    }
    return r;
}

// how much of the true reward a policy loses against the best policy of a grid
real_t loss_of(const Grid &env, const DynMat<real_t> &policy)
{
    return expected_value_difference(env, env.rewards(), policy, env.start_distribution(), GAMMA,
                                     env.max_steps());
}

// the same for the best policy of `rewards`
real_t evd(const Grid &env, const DynVec<real_t> &rewards)
{
    return loss_of(env, optimal_policy(env, rewards, GAMMA));
}

// episodes of a stochastic tabular policy, as AIRL's discriminator takes them
Transitions sample(Grid env, const DynMat<real_t> &policy, uint_t episodes, std::mt19937_64 &rng)
{
    Transitions steps;
    std::uniform_real_distribution<real_t> u(0.0, 1.0);
    for (uint_t e = 0; e < episodes; ++e)
    {
        auto time_step = env.reset(static_cast<uint_t>(rng()));
        auto s = time_step.observation();
        while (!time_step.last())
        {
            real_t draw = u(rng);
            uint_t a = 0;
            while (a + 1 < env.n_actions() && draw > policy(s, a))
            {
                draw -= policy(s, a);
                ++a;
            }
            time_step = env.step(a);
            const auto next = time_step.observation();
            steps.add(input_of(env, s), a, input_of(env, next), env.is_terminal(next));
            s = next;
        }
    }
    return steps;
}

// the log-probabilities of a tabular policy, the cell read from the one-hot part of the input
bitrl::rl::irl::LogProbFn log_prob_of(const DynMat<real_t> &policy)
{
    std::vector<float> values(policy.size());
    for (Eigen::Index s = 0; s < policy.rows(); ++s)
    {
        for (Eigen::Index a = 0; a < policy.cols(); ++a)
        {
            values[s * policy.cols() + a] = static_cast<float>(std::log(policy(s, a)));
        }
    }
    const auto table = torch::tensor(values).reshape({policy.rows(), policy.cols()});
    return [table](const torch::Tensor &states, const torch::Tensor &actions)
    {
        const auto cells =
            states.index({torch::indexing::Slice(), torch::indexing::Slice(N_FEATURES)}).argmax(1);
        return table.index({cells, actions});
    };
}

struct AIRLRun
{
    DynVec<real_t> rewards; // g of every cell of the maze
    DynVec<real_t> shifted; // g of every cell of the shifted maze
    DynVec<real_t> terrain; // g of each terrain
    DynMat<real_t> policy;  // AIRL's own policy, at the end
    real_t h_correlation{0.0};
};

AIRLRun run_airl(const Grid &maze, const Grid &shifted,
                 const AIRLDiscriminator::demonstrations_type &demos, uint_t iterations,
                 uint_t seed, bool verbose, const DynVec<real_t> &expert_values)
{
    AIRLDiscriminatorConfig config;
    config.gamma = GAMMA;
    config.inputs = {0, 1, 2, 3};
    for (uint_t s = 0; s < Grid::N_STATES; ++s)
    {
        config.shaping_inputs.push_back(N_FEATURES + s);
    }
    config.seed = seed;
    const auto goal = [](const auto &t)
    {
        const auto &last = t.states.back();
        return last[N_FEATURES - 1] > 0.5; // its goal feature
    };
    AIRLDiscriminator discriminator(demos, N_INPUTS, Grid::N_ACTIONS, config, goal);
    std::mt19937_64 rng(seed);

    AIRLRun run;
    if (verbose)
    {
        std::printf(
            "   iteration   D on the expert   D on the policy   EVD of the best policy of g\n");
    }
    for (uint_t it = 0; it <= iterations; ++it)
    {
        // the policy: the soft-optimal policy of g, which is what AIRL's policy step converges to
        run.rewards = rewards_of(maze, discriminator);
        run.policy = soft_value_iteration(maze, run.rewards, GAMMA).policy;
        if (it == iterations)
        {
            break;
        }
        const auto steps = sample(maze, run.policy, 10, rng);
        const auto stats = discriminator.update(steps, log_prob_of(run.policy));
        if (verbose && (it % 50 == 0 || it + 1 == iterations))
        {
            std::printf("   %9lu   %15.3f   %15.3f   %27.4f\n", it, stats.expert_probability,
                        stats.policy_probability, evd(maze, run.rewards));
        }
    }
    run.shifted = rewards_of(shifted, discriminator);
    run.terrain = DynVec<real_t>(N_FEATURES);
    for (uint_t k = 0; k < N_FEATURES; ++k)
    {
        state_vector x(N_INPUTS, 0.0);
        x[k] = 1.0;
        run.terrain[k] = discriminator.reward(x);
    }
    // h of the cells, against the expert's values, over the cells that are neither walls nor
    // the goal
    std::vector<real_t> h;
    std::vector<real_t> v;
    for (uint_t s = 0; s < maze.n_states(); ++s)
    {
        if (maze.cell(s) == '#' || maze.is_terminal(s))
        {
            continue;
        }
        h.push_back(discriminator.shaping(input_of(maze, s)));
        v.push_back(expert_values[s]);
    }
    const auto mean = [](const std::vector<real_t> &x)
    {
        real_t m = 0.0;
        for (const auto y : x)
        {
            m += y;
        }
        return m / static_cast<real_t>(x.size());
    };
    const auto mh = mean(h);
    const auto mv = mean(v);
    real_t shv = 0.0;
    real_t shh = 0.0;
    real_t svv = 0.0;
    for (std::size_t i = 0; i < h.size(); ++i)
    {
        shv += (h[i] - mh) * (v[i] - mv);
        shh += (h[i] - mh) * (h[i] - mh);
        svv += (v[i] - mv) * (v[i] - mv);
    }
    run.h_correlation = shv / std::sqrt(shh * svv);
    return run;
}

void print_maze(const std::vector<std::string> &a, const std::vector<std::string> &b)
{
    for (std::size_t r = 0; r < a.size(); ++r)
    {
        std::printf("   %s      %s\n", a[r].c_str(), b[r].c_str());
    }
}

void record(Grid env, const std::vector<uint_t> &actions, const std::string &file)
{
    record_demonstrations(
        env, [&actions](uint_t s) { return actions[s]; }, 20, 100000)
        .save_csv(file);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 50;
    uint_t iterations = 300;
    uint_t n_seeds = 3;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--demonstrations")
        {
            n_demonstrations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--iterations")
        {
            iterations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--seeds")
        {
            n_seeds = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    const auto start = std::chrono::steady_clock::now();

    auto maze = make_grid(MAZE);
    const auto shifted = make_grid(SHIFTED);
    std::printf("1. The maze the expert shows the way in, and the same maze with its gap moved\n");
    print_maze(MAZE, SHIFTED);

    // the expert: the best policy of the true reward in the first maze
    const auto expert_policy = optimal_policy(maze, maze.rewards(), GAMMA);
    const auto expert = greedy_actions(expert_policy);
    const auto demos_of_cells = record_demonstrations(
        maze, [&expert](uint_t s) { return expert[s]; }, n_demonstrations);
    AIRLDiscriminator::demonstrations_type demos;
    for (uint_t i = 0; i < demos_of_cells.size(); ++i)
    {
        const auto &t = demos_of_cells[i];
        AIRLDiscriminator::trajectory_type v;
        for (const auto s : t.states)
        {
            v.states.push_back(input_of(maze, s));
        }
        v.actions = t.actions;
        v.rewards = t.rewards;
        demos.add(std::move(v));
    }
    std::printf("   %lu demonstrations of the expert, %.1f steps on average\n", n_demonstrations,
                static_cast<real_t>(demos.n_steps()) / static_cast<real_t>(demos.size()));

    // the expert's value of every cell, for h
    DynVec<real_t> expert_values(maze.n_states());
    for (uint_t s = 0; s < maze.n_states(); ++s)
    {
        DynVec<real_t> at = DynVec<real_t>::Zero(maze.n_states());
        at[s] = 1.0;
        expert_values[s] =
            policy_value(maze, expert_policy, maze.rewards(), at, GAMMA, maze.max_steps());
    }

    std::printf("\n2. AIRL, seed 0: %lu iterations of 10 episodes of its policy\n", iterations);
    const auto airl = run_airl(maze, shifted, demos, iterations, 0, true, expert_values);

    std::printf("\n3. What it recovered\n");
    std::printf("   %-24s   road  grass  water   goal\n", "");
    std::printf("   %-24s", "g, AIRL");
    for (uint_t k = 0; k < N_FEATURES; ++k)
    {
        std::printf(" %+6.2f", airl.terrain[k]);
    }
    std::printf("\n   %-24s", "the true reward");
    for (uint_t k = 0; k < N_FEATURES; ++k)
    {
        std::printf(" %+6.2f", maze.weights()[k]);
    }
    std::printf("\n   correlation of h with the expert's values, over the open cells: %.2f\n",
                airl.h_correlation);

    // maximum-entropy IRL on the same demonstrations, from their starts and with a prior
    MaxEntIRLConfig me_config;
    me_config.gamma = GAMMA;
    me_config.horizon = maze.max_steps();
    me_config.l2 = 1.0 / static_cast<real_t>(n_demonstrations);
    me_config.max_iterations = 5000;
    const auto maxent = MaxEntIRL(me_config).fit(
        maze, maze.features(), start_distribution(demos_of_cells, maze.n_states()), demos_of_cells);
    const auto linear = [](const Grid &env, const DynVec<real_t> &w)
    { return DynVec<real_t>((env.features() * w.transpose()).transpose()); };
    DynVec<real_t> goal_only = DynVec<real_t>::Zero(N_FEATURES);
    goal_only[N_FEATURES - 1] = 1.0;

    std::printf("\n4. After the change: the EVD of each reward's best policy, planned in each "
                "maze, and of the policies as they are\n");
    std::printf("   %-40s %12s %12s\n", "", "its maze", "gap moved");
    const auto row = [](const char *name, real_t a, real_t b)
    { std::printf("   %-40s %12.4f %12.4f\n", name, a, b); };
    row("the true reward", evd(maze, maze.rewards()), evd(shifted, shifted.rewards()));
    row("AIRL's g", evd(maze, airl.rewards), evd(shifted, airl.shifted));
    row("maximum-entropy IRL", evd(maze, linear(maze, maxent.weights)),
        evd(shifted, linear(shifted, maxent.weights)));
    row("only the goal", evd(maze, linear(maze, goal_only)),
        evd(shifted, linear(shifted, goal_only)));
    row("the expert's policy, as it is", loss_of(maze, expert_policy),
        loss_of(shifted, expert_policy));
    row("AIRL's policy, as it is", loss_of(maze, airl.policy), loss_of(shifted, airl.policy));
    const auto random = uniform_policy(maze.n_states(), maze.n_actions());
    row("moving at random", loss_of(maze, random), loss_of(shifted, random));

    std::printf("\n   AIRL from other seeds\n");
    std::printf("   %4s   %6s %6s %6s %6s   %8s %12s %12s\n", "seed", "road", "grass", "water",
                "goal", "corr(h)", "its maze", "gap moved");
    for (uint_t seed = 1; seed < n_seeds; ++seed)
    {
        const auto r = run_airl(maze, shifted, demos, iterations, seed, false, expert_values);
        std::printf("   %4lu   %+6.2f %+6.2f %+6.2f %+6.2f   %8.2f %12.4f %12.4f\n", seed,
                    r.terrain[0], r.terrain[1], r.terrain[2], r.terrain[3], r.h_correlation,
                    evd(maze, r.rewards), evd(shifted, r.shifted));
    }

    // episodes in the shifted maze, for the GIF
    record(shifted, expert, "old_policy_shifted.csv");
    record(shifted, greedy_actions(optimal_policy(shifted, airl.shifted, GAMMA)),
           "airl_shifted.csv");
    std::ofstream map_file("feature_grid_shifted.txt");
    for (const auto &line : SHIFTED)
    {
        map_file << line << "\n";
    }
    std::printf("\n   wrote old_policy_shifted.csv, airl_shifted.csv and feature_grid_shifted.txt "
                "in %.0f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    return 0;
}
