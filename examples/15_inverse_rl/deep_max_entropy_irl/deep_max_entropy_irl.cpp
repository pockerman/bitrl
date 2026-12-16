// Deep maximum-entropy inverse RL (Wulfmeier et al., 2015): a reward that is a neural network of
// the features of a cell, for a reward a linear one cannot express.
//
// The grid of this example has marshes: grass next to water is far worse than grass elsewhere,
// while a road next to water is as good as any road. The features of a cell are its terrain and
// whether it is next to water; no weighted sum of them gives that reward.
//
// 1. The true reward, the expert and its demonstrations.
// 2. Deep and linear maximum-entropy IRL, the same optimiser and the same steps: the objective
//    they ascend, and the log-likelihood of the demonstrations.
// 3. The rewards they recovered, for each kind of cell.
// 4. On a grid the expert never saw: the best policy of each reward, scored by the true reward.
// 5. Both again, from where the demonstrations started rather than from the grid's own starts, as
//    in Ziebart et al. (2008), and with a standard normal prior on the rewards of the states.
//
// Writes expert_marsh.csv, deep_marsh.csv, linear_marsh.csv and feature_grid_marsh.txt, which
// examples/tools/feature_grid_gif.py draws.
//
// Usage: deep_max_entropy_irl [--demonstrations 50] [--iterations 300]

#include "bitrl/rl/irl/deep_max_entropy_irl.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/planning.h"

#include <any>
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
using bitrl::envs::irl::LearnedReward;
using bitrl::rl::irl::DeepMaxEntIRL;
using bitrl::rl::irl::DeepMaxEntIRLConfig;
using bitrl::rl::irl::DeepMaxEntIRLResult;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::policy_value;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::start_distribution;
using bitrl::rl::irl::state_visits;
using bitrl::rl::irl::uniform_policy;

typedef FeatureGridWorld<8, 10> Grid;

// the grid the expert shows: roads along the lakes, dry grass to cut corners, marsh to avoid
const std::vector<std::string> MAP = {
    "S...gggggg", //
    "gww.gggggg", //
    "gww.ggwwgg", //
    "g...ggwwgg", //
    "gggggggggg", //
    "ggwww.gggg", //
    "ggwww.gggg", //
    "S.....gggG", //
};

// a grid the expert never saw
const std::vector<std::string> NEW_GRID = {
    "S...gggggg", //
    "ggg.gwwwgg", //
    "ggg.gwwwgg", //
    "ggg......g", //
    "gwwwwwww.g", //
    "g........g", //
    "gggggg.ggg", //
    "S.....g..G", //
};

const real_t GAMMA = 0.95;
const real_t ROAD = -0.05, DRY_GRASS = -0.1, MARSH = -1.0, WATER = -1.0, GOAL = 1.0;

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

bool next_to_water(const Grid &env, uint_t s)
{
    const auto r = static_cast<int>(Grid::row(s));
    const auto c = static_cast<int>(Grid::col(s));
    const int dr[] = {-1, 0, 1, 0};
    const int dc[] = {0, 1, 0, -1};
    for (int k = 0; k < 4; ++k)
    {
        const int nr = r + dr[k];
        const int nc = c + dc[k];
        if (nr >= 0 && nr < 8 && nc >= 0 && nc < 10 && env.cell(Grid::state(nr, nc)) == 'w')
        {
            return true;
        }
    }
    return false;
}

// road, grass, water, goal, and whether the cell is next to water
DynMat<real_t> features_of(const Grid &env)
{
    DynMat<real_t> features(env.n_states(), 5);
    features.leftCols(4) = env.features();
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        features(s, 4) = next_to_water(env, s) ? 1.0 : 0.0;
    }
    return features;
}

// the true reward: grass next to water is a marsh
DynVec<real_t> true_rewards(const Grid &env)
{
    DynVec<real_t> rewards(env.n_states());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        switch (env.cell(s))
        {
        case 'g':
            rewards[s] = next_to_water(env, s) ? MARSH : DRY_GRASS;
            break;
        case 'w':
            rewards[s] = WATER;
            break;
        case 'G':
            rewards[s] = GOAL;
            break;
        default:
            rewards[s] = ROAD;
        }
    }
    return rewards;
}

// how much of the true reward the best policy of `rewards` loses
real_t evd(const Grid &env, const DynVec<real_t> &rewards)
{
    const auto truth = true_rewards(env);
    return expected_value_difference(env, truth, optimal_policy(env, rewards, GAMMA),
                                     env.start_distribution(), GAMMA, env.max_steps());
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

// the demonstrations of the best policy of `rewards`, with the true rewards recorded
auto demonstrations_of(const Grid &env, const DynVec<real_t> &rewards, uint_t n, uint_t seed)
{
    const auto actions = greedy_actions(optimal_policy(env, rewards, GAMMA));
    const auto truth = true_rewards(env);
    LearnedReward learned(env, [truth](uint_t s_next) { return truth[s_next]; });
    return record_demonstrations(
        learned, [&actions](uint_t s) { return actions[s]; }, n, seed);
}

// the kinds of cell, by their features
struct Kind
{
    const char *name;
    char cell;
    bool wet;
    real_t truth;
};
const Kind KINDS[] = {{"road", '.', false, ROAD},           {"road by water", '.', true, ROAD},
                      {"dry grass", 'g', false, DRY_GRASS}, {"marsh", 'g', true, MARSH},
                      {"water", 'w', true, WATER},          {"goal", 'G', false, GOAL}};

// the mean reward of every kind of cell, over the cells of that kind on `env`
real_t mean_of(const Grid &env, const DynVec<real_t> &rewards, const Kind &kind)
{
    real_t total = 0.0;
    uint_t n = 0;
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        const bool same_cell = env.cell(s) == kind.cell || (kind.cell == '.' && env.cell(s) == 'S');
        if (same_cell &&
            (kind.cell == 'w' || kind.cell == 'G' || next_to_water(env, s) == kind.wet))
        {
            total += rewards[s];
            ++n;
        }
    }
    return n > 0 ? total / static_cast<real_t>(n) : 0.0;
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 50;
    uint_t iterations = 300;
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
    }

    const auto env = make_grid(MAP);
    const auto new_grid = make_grid(NEW_GRID);
    const auto features = features_of(env);
    const auto truth = true_rewards(env);
    const auto demos = demonstrations_of(env, truth, n_demonstrations, 0);

    std::printf("1. The true reward of entering a cell, and the expert's %lu demonstrations\n",
                n_demonstrations);
    {
        uint_t steps = 0;
        std::vector<uint_t> entered(6, 0);
        for (const auto &t : demos)
        {
            for (std::size_t i = 1; i < t.states.size(); ++i)
            {
                ++steps;
                for (uint_t k = 0; k < 6; ++k)
                {
                    const auto s = t.states[i];
                    const auto &kind = KINDS[k];
                    const bool same_cell =
                        env.cell(s) == kind.cell || (kind.cell == '.' && env.cell(s) == 'S');
                    if (same_cell &&
                        (kind.cell == 'w' || kind.cell == 'G' || next_to_water(env, s) == kind.wet))
                    {
                        ++entered[k];
                    }
                }
            }
        }
        std::printf("   %-14s %7s %18s\n", "", "reward", "share of steps");
        for (uint_t k = 0; k < 6; ++k)
        {
            std::printf("   %-14s %+7.2f %17.1f%%\n", KINDS[k].name, KINDS[k].truth,
                        100.0 * entered[k] / steps);
        }
        std::printf("   %lu steps, %.1f an episode\n", steps,
                    static_cast<real_t>(steps) / n_demonstrations);
    }
    {
        // how soon the demonstrations reach the goal, against the soonest any policy can
        const DynVec<real_t> goal = features.col(3).transpose();
        const auto visits = state_visits(demos, env.n_states(), GAMMA);
        const auto soonest = optimal_policy(env, goal, GAMMA);
        std::printf(
            "   discounted visits to the goal: %.4f in the demonstrations, at most %.4f "
            "for any policy\n\n",
            visits.dot(goal),
            policy_value(env, soonest, goal, env.start_distribution(), GAMMA, env.max_steps()));
    }

    DeepMaxEntIRLConfig config;
    config.gamma = GAMMA;
    config.max_iterations = iterations;
    config.horizon = env.max_steps();
    DeepMaxEntIRL deep(5, config);
    config.hidden = {};
    DeepMaxEntIRL linear(5, config);
    const auto deep_result = deep.fit(env, features, env.start_distribution(), demos);
    const auto linear_result = linear.fit(env, features, env.start_distribution(), demos);

    std::printf("2. Deep (two layers of 32) and linear maximum-entropy IRL, Adam, from the same "
                "start\n");
    std::printf("     step      objective g      log-likelihood\n");
    std::printf("              deep   linear      deep   linear\n");
    for (uint_t k = 0; k <= iterations; ++k)
    {
        if (!(k < 3 || k % 50 == 0 || k == iterations))
        {
            continue;
        }
        std::printf("   %6lu %8.3f %8.3f  %8.3f %8.3f\n", k, deep_result.objectives[k],
                    linear_result.objectives[k], deep_result.log_likelihoods[k],
                    linear_result.log_likelihoods[k]);
    }
    std::printf(
        "   the gradient, the expert's visits less the policy's: deep %.3f, linear %.3f\n\n",
        deep_result.gradient_norms.back(), linear_result.gradient_norms.back());

    std::printf("3. The reward of each kind of cell, shifted so that a road is 0\n");
    std::printf("   %-14s %8s %8s %8s\n", "", "true", "deep", "linear");
    const auto deep_road = mean_of(env, deep_result.rewards, KINDS[0]);
    const auto linear_road = mean_of(env, linear_result.rewards, KINDS[0]);
    for (const auto &kind : KINDS)
    {
        std::printf("   %-14s %+8.2f %+8.2f %+8.2f\n", kind.name, kind.truth - ROAD,
                    mean_of(env, deep_result.rewards, kind) - deep_road,
                    mean_of(env, linear_result.rewards, kind) - linear_road);
    }
    std::printf("\n");

    std::printf("4. The EVD of the best policy of each reward\n");
    const auto new_features = features_of(new_grid);
    const auto deep_new = deep.rewards(new_features);
    const auto linear_new = linear.rewards(new_features);
    std::printf("   %-24s %10s %10s\n", "", "its grid", "new grid");
    std::printf("   %-24s %10.4f %10.4f\n", "the true reward", evd(env, truth),
                evd(new_grid, true_rewards(new_grid)));
    std::printf("   %-24s %10.4f %10.4f\n", "deep", evd(env, deep_result.rewards),
                evd(new_grid, deep_new));
    std::printf("   %-24s %10.4f %10.4f\n", "linear", evd(env, linear_result.rewards),
                evd(new_grid, linear_new));
    const auto random = uniform_policy(env.n_states(), env.n_actions());
    std::printf("   %-24s %10.4f %10.4f\n", "moving at random",
                expected_value_difference(env, truth, random, env.start_distribution(), GAMMA,
                                          env.max_steps()),
                expected_value_difference(new_grid, true_rewards(new_grid), random,
                                          new_grid.start_distribution(), GAMMA,
                                          new_grid.max_steps()));

    std::printf("\n5. From where the demonstrations started, with a standard normal prior on the "
                "rewards\n");
    const auto demo_start = start_distribution(demos, env.n_states());
    {
        const DynVec<real_t> goal = features.col(3).transpose();
        const auto soonest = optimal_policy(env, goal, GAMMA);
        std::printf(
            "   discounted visits to the goal: %.4f in the demonstrations, at most %.4f for "
            "any policy\n   from their starts\n",
            state_visits(demos, env.n_states(), GAMMA).dot(goal),
            policy_value(env, soonest, goal, demo_start, GAMMA, env.max_steps()));
    }
    DeepMaxEntIRLConfig map_config = config;
    map_config.hidden = DeepMaxEntIRLConfig{}.hidden;
    map_config.reward_l2 = 1.0 / static_cast<real_t>(n_demonstrations);
    DeepMaxEntIRL deep_map(5, map_config);
    map_config.hidden = {};
    DeepMaxEntIRL linear_map(5, map_config);
    const auto deep_map_result = deep_map.fit(env, features, demo_start, demos);
    const auto linear_map_result = linear_map.fit(env, features, demo_start, demos);
    std::printf("   an L2 penalty of %.3f on the rewards; the objective g less the penalty\n",
                map_config.reward_l2);
    std::printf("     step      objective g      log-likelihood         gradient\n");
    std::printf("              deep   linear      deep   linear      deep   linear\n");
    for (uint_t k = 0; k <= iterations; ++k)
    {
        if (!(k % 50 == 0 || k == iterations))
        {
            continue;
        }
        std::printf("   %6lu %8.3f %8.3f  %8.3f %8.3f  %8.3f %8.3f\n", k,
                    deep_map_result.objectives[k], linear_map_result.objectives[k],
                    deep_map_result.log_likelihoods[k], linear_map_result.log_likelihoods[k],
                    deep_map_result.gradient_norms[k], linear_map_result.gradient_norms[k]);
    }
    std::printf("   %-14s %8s %8s %8s\n", "", "true", "deep", "linear");
    const auto deep_map_road = mean_of(env, deep_map_result.rewards, KINDS[0]);
    const auto linear_map_road = mean_of(env, linear_map_result.rewards, KINDS[0]);
    for (const auto &kind : KINDS)
    {
        std::printf("   %-14s %+8.2f %+8.2f %+8.2f\n", kind.name, kind.truth - ROAD,
                    mean_of(env, deep_map_result.rewards, kind) - deep_map_road,
                    mean_of(env, linear_map_result.rewards, kind) - linear_map_road);
    }
    std::printf("   %-24s %10s %10s\n", "EVD", "its grid", "new grid");
    std::printf("   %-24s %10.4f %10.4f\n", "deep", evd(env, deep_map_result.rewards),
                evd(new_grid, deep_map.rewards(new_features)));
    std::printf("   %-24s %10.4f %10.4f\n", "linear", evd(env, linear_map_result.rewards),
                evd(new_grid, linear_map.rewards(new_features)));

    // episodes on the new grid, for the GIF
    demonstrations_of(new_grid, true_rewards(new_grid), 20, 100000).save_csv("expert_marsh.csv");
    demonstrations_of(new_grid, deep_new, 20, 100000).save_csv("deep_marsh.csv");
    demonstrations_of(new_grid, linear_new, 20, 100000).save_csv("linear_marsh.csv");
    std::ofstream map_file("feature_grid_marsh.txt");
    for (const auto &row : new_grid.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote expert_marsh.csv, deep_marsh.csv, linear_marsh.csv and "
                "feature_grid_marsh.txt\n");
    return 0;
}
