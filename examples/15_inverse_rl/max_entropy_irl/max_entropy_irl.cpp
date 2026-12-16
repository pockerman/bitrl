// Maximum-entropy inverse RL (Ziebart et al., 2008): the reward of the expert, recovered from its
// demonstrations, and taken to a grid the expert never saw.
//
// 1. The expert of expert_demonstrations, its demonstrations and their feature expectations.
// 2. Gradient ascent on the log-likelihood of the demonstrations: the gradient, the likelihood,
//    and what the best policy of the reward found so far is worth under the true reward.
// 3. The reward it recovered, against the true one and the last weights of apprenticeship
//    learning.
// 4. On a new grid with the same terrain: the best policy of each reward, scored by the true
//    reward, and how that depends on the number of demonstrations.
// 5. The same fit from where the demonstrations started rather than from the grid's own starts, as
//    in Ziebart et al. (2008): whether it converges, the reward it recovers, and its EVD on both
//    grids.
//
// Writes expert_new_grid.csv, maxent_new_grid.csv, apprenticeship_new_grid.csv and
// feature_grid_new_grid.txt, which examples/tools/feature_grid_gif.py draws.
//
// Usage: max_entropy_irl [--demonstrations 50] [--iterations 200]

#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/apprenticeship_learning.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/planning.h"

#include <algorithm>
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
using bitrl::rl::irl::ApprenticeshipLearning;
using bitrl::rl::irl::ApprenticeshipLearningConfig;
using bitrl::rl::irl::expected_value_difference;
using bitrl::rl::irl::expected_visits;
using bitrl::rl::irl::feature_expectations;
using bitrl::rl::irl::MaxEntIRL;
using bitrl::rl::irl::MaxEntIRLConfig;
using bitrl::rl::irl::MaxEntIRLResult;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::start_distribution;
using bitrl::rl::irl::uniform_policy;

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

// a grid the expert never saw, of the same terrain: the goal in another corner, a lake to go
// round, and a short cut through the grass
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
const char *TERRAIN[] = {"road", "grass", "water", "goal"};

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

DynVec<real_t> rewards_of(const Grid &env, const DynVec<real_t> &weights)
{
    return (env.features() * weights.transpose()).transpose();
}

// how much of the true reward the best policy of `weights` loses, against the best policy
real_t evd(const Grid &env, const DynVec<real_t> &weights)
{
    const auto policy = optimal_policy(env, rewards_of(env, weights), GAMMA);
    return expected_value_difference(env, env.rewards(), policy, env.start_distribution(), GAMMA,
                                     env.max_steps());
}

real_t cosine(const DynVec<real_t> &a, const DynVec<real_t> &b)
{
    return a.dot(b) / (a.norm() * b.norm());
}

void print_weights(const DynVec<real_t> &w)
{
    const DynVec<real_t> unit = w / w.norm();
    for (Eigen::Index k = 0; k < unit.size(); ++k)
    {
        std::printf(" %+6.2f", unit[k]);
    }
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

const uint_t MAP_ITERATIONS = 5000;

// the steps of a fit, every `every`, and the last
void print_ascent(const Grid &env, const MaxEntIRLResult &fit, uint_t every)
{
    std::printf("     step   gradient   log-likelihood   EVD of its best policy   cosine to the "
                "true weights\n");
    const auto n_steps = fit.gradient_norms.size();
    for (uint_t k = every; k < n_steps + every - 1; k += every)
    {
        const auto step = std::min<uint_t>(k, n_steps - 1);
        const auto &w = fit.weight_history[step];
        std::printf("   %6lu   %8.4f   %14.4f   %22.4f   %28.2f\n", step, fit.gradient_norms[step],
                    fit.log_likelihoods[step], evd(env, w), cosine(w, env.weights()));
    }
    std::printf("   %s after %lu steps\n",
                fit.converged ? "the gradient came down to the tolerance" : "stopped",
                static_cast<uint_t>(n_steps - 1));
}

// the weights a fit found, and the EVD of their best policy on both grids
void print_found(const Grid &env, const Grid &new_grid, const char *name,
                 const MaxEntIRLResult &fit)
{
    std::printf("   %-34s   road  grass  water   goal\n", "");
    std::printf("   %-34s", name);
    print_weights(fit.weights);
    std::printf("   cosine %.2f\n", cosine(fit.weights, env.weights()));
    std::printf("   %.1f times the length of the true weights; EVD of its best policy %.4f on its "
                "grid, %.4f on the new one\n",
                fit.weights.norm() / env.weights().norm(), evd(env, fit.weights),
                evd(new_grid, fit.weights));
}

void record(Grid env, const DynVec<real_t> &weights, const std::string &file)
{
    const auto actions = greedy_actions(optimal_policy(env, rewards_of(env, weights), GAMMA));
    record_demonstrations(
        env, [&actions](uint_t s) { return actions[s]; }, 20, 100000)
        .save_csv(file);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 50;
    uint_t iterations = 200;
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

    auto env = make_grid(MAP);
    auto new_grid = make_grid(NEW_GRID);

    // the expert: the best policy of the true reward
    const auto expert = optimal_policy(env, env.rewards(), GAMMA);
    const auto expert_actions = greedy_actions(expert);
    const auto expert_of = [&expert_actions](uint_t s) { return expert_actions[s]; };
    const auto demos = record_demonstrations(env, expert_of, n_demonstrations);

    std::printf("1. The expert's feature expectations, discount %.2f, from %lu demonstrations\n",
                GAMMA, n_demonstrations);
    const auto mu_expert = feature_expectations(demos, env.features(), GAMMA);
    std::printf("  ");
    for (Eigen::Index k = 0; k < mu_expert.size(); ++k)
    {
        std::printf(" %s %.3f", TERRAIN[k], mu_expert[k]);
    }
    std::printf("\n\n");

    MaxEntIRLConfig config;
    config.gamma = GAMMA;
    config.max_iterations = iterations;
    config.horizon = env.max_steps();
    const MaxEntIRL maxent(config);
    const auto result = maxent.fit(env, env.features(), env.start_distribution(), demos);

    std::printf("2. Gradient ascent on the log-likelihood, from weights of 0\n");
    std::printf("     step   gradient   log-likelihood   EVD of its best policy   cosine to the "
                "true weights\n");
    const auto n_steps = result.gradient_norms.size();
    for (uint_t k = 0; k < n_steps; ++k)
    {
        const bool shown = k < 5 || k % 25 == 0 || k + 1 == n_steps;
        if (!shown)
        {
            continue;
        }
        const auto &w = result.weight_history[k];
        std::printf("   %6lu   %8.4f   %14.4f   %22.4f", k, result.gradient_norms[k],
                    result.log_likelihoods[k], evd(env, w));
        if (w.norm() > 0.0)
        {
            std::printf("   %28.2f\n", cosine(w, env.weights()));
        }
        else
        {
            std::printf("   %28s\n", "-");
        }
    }
    std::printf("   %s after %lu steps; the expert itself has a log-likelihood of 0\n\n",
                result.converged ? "the gradient came down to the tolerance" : "stopped",
                static_cast<uint_t>(n_steps - 1));

    std::printf("3. The reward it recovered (weights of unit length)\n");
    std::printf("   %-34s   road  grass  water   goal\n", "");
    std::printf("   %-34s", "the true reward");
    print_weights(env.weights());
    std::printf("\n   %-34s", "maximum-entropy IRL");
    print_weights(result.weights);
    std::printf("   cosine %.2f\n", cosine(result.weights, env.weights()));

    ApprenticeshipLearningConfig al_config;
    al_config.gamma = GAMMA;
    al_config.epsilon = 0.01;
    al_config.max_iterations = 30;
    al_config.horizon = env.max_steps();
    const auto apprenticeship = ApprenticeshipLearning(al_config).fit(
        env, env.features(), env.start_distribution(), mu_expert,
        uniform_policy(env.n_states(), env.n_actions()));
    const auto &al_weights = apprenticeship.weights.back();
    std::printf("   %-34s", "apprenticeship learning, last");
    print_weights(al_weights);
    std::printf("   cosine %.2f\n", cosine(al_weights, env.weights()));
    std::printf("   %-34s", "maximum-entropy IRL, as found");
    for (Eigen::Index k = 0; k < result.weights.size(); ++k)
    {
        std::printf(" %+6.2f", result.weights[k]);
    }
    std::printf(
        "\n   %.1f times the length of the true weights: the scale says how sure the expert "
        "is\n\n",
        result.weights.norm() / env.weights().norm());

    std::printf("4. On a grid the expert never saw: the EVD of the best policy of each reward\n");
    const DynVec<real_t> goal_only = (DynVec<real_t>(4) << 0.0, 0.0, 0.0, 1.0).finished();
    std::printf("   %-34s %10s %10s\n", "", "its grid", "new grid");
    std::printf("   %-34s %10.4f %10.4f\n", "the true reward", evd(env, env.weights()),
                evd(new_grid, env.weights()));
    std::printf("   %-34s %10.4f %10.4f\n", "maximum-entropy IRL", evd(env, result.weights),
                evd(new_grid, result.weights));
    std::printf("   %-34s %10.4f %10.4f\n", "apprenticeship learning, last", evd(env, al_weights),
                evd(new_grid, al_weights));
    std::printf("   %-34s %10.4f %10.4f\n", "only the goal", evd(env, goal_only),
                evd(new_grid, goal_only));
    const auto random = uniform_policy(env.n_states(), env.n_actions());
    std::printf("   %-34s %10.4f %10.4f\n", "moving at random",
                expected_value_difference(env, env.rewards(), random, env.start_distribution(),
                                          GAMMA, env.max_steps()),
                expected_value_difference(new_grid, new_grid.rewards(), random,
                                          new_grid.start_distribution(), GAMMA,
                                          new_grid.max_steps()));

    std::printf("\n   and with more or fewer demonstrations\n");
    std::printf("   %14s %10s %10s %10s\n", "demonstrations", "its grid", "new grid", "cosine");
    for (const uint_t n : {5ul, 50ul, 500ul})
    {
        const auto more = record_demonstrations(env, expert_of, n, 1000);
        const auto fit = maxent.fit(env, env.features(), env.start_distribution(), more);
        std::printf("   %14lu %10.4f %10.4f %10.2f\n", n, evd(env, fit.weights),
                    evd(new_grid, fit.weights), cosine(fit.weights, env.weights()));
    }

    std::printf("\n5. From where the demonstrations started, not from the grid's own starts\n");
    const auto demo_start = start_distribution(demos, env.n_states());
    const auto goal_count = [&](const DynVec<real_t> &start)
    {
        const DynVec<real_t> mu =
            expected_visits(env, expert, start, GAMMA, env.max_steps()) * env.features();
        return mu[3];
    };
    std::printf(
        "   the discounted count of the goal: %.3f in the demonstrations; the expert's "
        "policy\n   expects %.3f from the grid's starts and %.3f from the demonstrations'\n",
        mu_expert[3], goal_count(env.start_distribution()), goal_count(demo_start));
    const auto own = maxent.fit(env, env.features(), demo_start, demos);
    print_ascent(env, own, 25);
    print_found(env, new_grid, "from the demonstrations' starts", own);

    // a prior on the weights, a standard normal: an L2 penalty of 1/m on the average over the m
    // demonstrations, and more steps
    MaxEntIRLConfig map_config = config;
    map_config.l2 = 1.0 / static_cast<real_t>(n_demonstrations);
    map_config.max_iterations = MAP_ITERATIONS;
    const MaxEntIRL map_maxent(map_config);
    std::printf(
        "\n   and with a standard normal prior on the weights, an L2 penalty of %.3f, for up "
        "to %lu steps\n",
        map_config.l2, MAP_ITERATIONS);
    const auto map = map_maxent.fit(env, env.features(), demo_start, demos);
    print_ascent(env, map, 500);
    print_found(env, new_grid, "with the prior", map);

    std::printf("\n   both, with more or fewer demonstrations\n");
    std::printf("   %14s %10s %10s %10s %10s\n", "demonstrations", "its grid", "new grid", "cosine",
                "converged");
    for (const uint_t n : {5ul, 50ul, 500ul})
    {
        const auto more = record_demonstrations(env, expert_of, n, 1000);
        MaxEntIRLConfig n_config = map_config;
        n_config.l2 = 1.0 / static_cast<real_t>(n);
        const auto fit = MaxEntIRL(n_config).fit(env, env.features(),
                                                 start_distribution(more, env.n_states()), more);
        std::printf("   %14lu %10.4f %10.4f %10.2f %10s\n", n, evd(env, fit.weights),
                    evd(new_grid, fit.weights), cosine(fit.weights, env.weights()),
                    fit.converged
                        ? (std::to_string(fit.gradient_norms.size() - 1) + " steps").c_str()
                        : "no");
    }

    // episodes on the new grid, for the GIF
    record(new_grid, env.weights(), "expert_new_grid.csv");
    record(new_grid, result.weights, "maxent_new_grid.csv");
    record(new_grid, al_weights, "apprenticeship_new_grid.csv");
    std::ofstream map_file("feature_grid_new_grid.txt");
    for (const auto &row : new_grid.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote expert_new_grid.csv, maxent_new_grid.csv, apprenticeship_new_grid.csv "
                "and feature_grid_new_grid.txt\n");
    return 0;
}
