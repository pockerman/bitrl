// Apprenticeship learning (Abbeel and Ng, 2004): policies that do as well as the expert under every
// reward linear in the features, found from the expert's demonstrations without its reward.
//
// 1. The expert of expert_demonstrations, its demonstrations and their feature expectations.
// 2. The projection method, an iteration a policy: the margin, the reward weights of the policy,
//    and what it is worth under the true reward.
// 3. What it found: the mixture and the closest policy, against the expert and a random policy;
//    the weights are not the true reward.
// 4. From starts the expert never used: the policy apprenticeship learning found, the expert, and
//    a behaviour cloning table of the same demonstrations.
//
// Writes apprenticeship_new_starts.csv, clone_new_starts.csv and feature_grid_new_starts.txt,
// which examples/tools/feature_grid_gif.py draws.
//
// Usage: apprenticeship_learning [--demonstrations 50] [--iterations 30]

#include "bitrl/rl/irl/apprenticeship_learning.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/behaviour_cloning.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"

#include <any>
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
using bitrl::rl::irl::ApprenticeshipLearning;
using bitrl::rl::irl::ApprenticeshipLearningConfig;
using bitrl::rl::irl::deterministic_policy;
using bitrl::rl::irl::expected_visits;
using bitrl::rl::irl::feature_expectations;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::TabularBehaviourCloning;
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

// the same grid, with starts the expert never used, as in behaviour_cloning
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

const real_t GAMMA = 0.95;
const char *TERRAIN[] = {"road", "grass", "water", "goal"};

Grid make_grid(const std::vector<std::string> &map)
{
    Grid env;
    env.make("v0", {{"map", std::any(map)}}, {});
    return env;
}

// the discounted return of a tabular policy under the true reward, from the known dynamics
real_t value(const Grid &env, const DynMat<real_t> &policy)
{
    const auto visits =
        expected_visits(env, policy, env.start_distribution(), GAMMA, env.max_steps());
    return (visits * env.features()).dot(env.weights());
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

void print_weights(const DynVec<real_t> &w)
{
    const DynVec<real_t> unit = w / w.norm();
    for (Eigen::Index k = 0; k < unit.size(); ++k)
    {
        std::printf(" %+6.2f", unit[k]);
    }
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 50;
    uint_t iterations = 30;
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
    ApprenticeshipLearningConfig config;
    config.gamma = GAMMA;
    config.epsilon = 0.01;
    config.max_iterations = iterations;
    config.horizon = env.max_steps();
    const ApprenticeshipLearning learner(config);

    // the expert: the best policy of the true reward
    const auto expert = learner.best_policy(env, env.features(), env.weights());
    const auto expert_actions = greedy_actions(expert);
    const auto demos = record_demonstrations(
        env, [&expert_actions](uint_t s) { return expert_actions[s]; }, n_demonstrations);
    const auto mu_expert = feature_expectations(demos, env.features(), GAMMA);
    const DynVec<real_t> mu_exact =
        expected_visits(env, expert, env.start_distribution(), GAMMA, env.max_steps()) *
        env.features();

    std::printf("1. The expert's feature expectations, discount %.2f\n", GAMMA);
    std::printf("   %-34s", "");
    for (const auto *name : TERRAIN)
    {
        std::printf(" %7s", name);
    }
    std::printf("\n   %-34s",
                ("from " + std::to_string(n_demonstrations) + " demonstrations").c_str());
    for (Eigen::Index k = 0; k < mu_expert.size(); ++k)
    {
        std::printf(" %7.3f", mu_expert[k]);
    }
    std::printf("\n   %-34s", "of its policy, from the dynamics");
    for (Eigen::Index k = 0; k < mu_exact.size(); ++k)
    {
        std::printf(" %7.3f", mu_exact[k]);
    }
    std::printf("\n   the demonstrations estimate them to within %.3f\n\n",
                (mu_expert - mu_exact).norm());

    std::printf("2. The projection method, from a policy that moves at random\n");
    const auto result = learner.fit(env, env.features(), env.start_distribution(), mu_expert,
                                    uniform_policy(env.n_states(), env.n_actions()));
    std::printf("   policy   margin   weights of its reward (unit length)    true value\n");
    std::printf("                       road  grass  water   goal\n");
    for (uint_t k = 0; k < result.policies.size(); ++k)
    {
        std::printf("   %6lu   %6.3f  ", k, result.margins[k]);
        if (k == 0)
        {
            std::printf(" %-27s", "(moves at random)");
        }
        else
        {
            print_weights(result.weights[k - 1]);
        }
        std::printf("   %+10.3f\n", value(env, result.policies[k]));
    }
    std::printf("   %s after %lu policies\n\n",
                result.converged ? "the margin came down to epsilon" : "stopped",
                static_cast<uint_t>(result.policies.size()));

    std::printf("3. What it found, by the true reward\n");
    const auto closest = result.closest(mu_expert);
    real_t mixture_value = 0.0;
    uint_t in_mixture = 0;
    for (uint_t k = 0; k < result.policies.size(); ++k)
    {
        mixture_value += result.mixture[k] * value(env, result.policies[k]);
        in_mixture += result.mixture[k] > 1.0e-9 ? 1 : 0;
    }
    std::printf("   the expert                              %+8.3f\n", value(env, expert));
    std::printf("   the mixture of %2lu policies              %+8.3f\n", in_mixture, mixture_value);
    std::printf("   the closest policy, %2lu                  %+8.3f\n", closest,
                value(env, result.policies[closest]));
    std::printf("   moving at random                        %+8.3f\n",
                value(env, result.policies.front()));
    const auto &w = result.weights.back();
    std::printf("   the last weights:");
    print_weights(w);
    std::printf("; the true ones:");
    print_weights(env.weights());
    std::printf("\n   cosine between them %.2f: the weights point where the policies fall short, "
                "they are not the reward\n\n",
                w.dot(env.weights()) / (w.norm() * env.weights().norm()));

    std::printf("4. From starts the expert never used\n");
    auto new_starts = make_grid(NEW_STARTS);
    TabularBehaviourCloning clone(env.n_states(), env.n_actions());
    clone.fit(demos);
    DynMat<real_t> clone_policy(env.n_states(), env.n_actions());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        clone_policy.row(s) = clone.probabilities(s);
    }
    std::printf("   the expert                              %+8.3f\n", value(new_starts, expert));
    std::printf("   the closest policy of apprenticeship    %+8.3f\n",
                value(new_starts, result.policies[closest]));
    std::printf("   behaviour cloning of the same demos     %+8.3f\n",
                value(new_starts, clone_policy));

    // episodes from the new starts, for the GIF
    const auto closest_actions = greedy_actions(result.policies[closest]);
    record_demonstrations(
        new_starts, [&](uint_t s) { return closest_actions[s]; }, 20, 100000)
        .save_csv("apprenticeship_new_starts.csv");
    std::mt19937_64 rng(5);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    record_demonstrations(
        new_starts, [&](uint_t s) { return clone.sample(s, uniform(rng)); }, 20, 100000)
        .save_csv("clone_new_starts.csv");
    std::ofstream map_file("feature_grid_new_starts.txt");
    for (const auto &row : new_starts.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote apprenticeship_new_starts.csv, clone_new_starts.csv and "
                "feature_grid_new_starts.txt\n");
    return 0;
}
