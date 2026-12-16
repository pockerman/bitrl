// Learning a reward from rankings (T-REX, Brown et al., 2019, and D-REX, Brown, Goo and Niekum,
// 2019): demonstrators that are all worse than the expert, ranked, and a reward that can lead
// further than the best of them.
//
// 1. Five demonstrators, the expert with more or less noise: what each is worth.
// 2. T-REX: comparisons of segments of the ranked demonstrations, a reward fitted to them, and how
//    good the best policy of that reward is, against the best demonstrator.
// 3. D-REX: the same with no ranking given, the demonstrations of the best demonstrator cloned,
//    and the clone's episodes with more and more noise ranked by the noise.
// 4. Against the alternatives: maximum-entropy IRL and behaviour cloning of the best
//    demonstrator, and every reward taken to a grid none of the demonstrators saw.
//
// Writes best_demonstrator.csv, trex_policy.csv, drex_policy.csv and feature_grid_map.txt, which
// examples/tools/feature_grid_gif.py draws.
//
// Usage: ranked_demonstrations [--episodes 5] [--pairs 1000] [--epochs 50]

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/rl/irl/behaviour_cloning.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/expected_visits.h"
#include "bitrl/rl/irl/linear_reward.h"
#include "bitrl/rl/irl/max_entropy_irl.h"
#include "bitrl/rl/irl/planning.h"
#include "bitrl/rl/irl/preferences.h"

#include <any>
#include <chrono>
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
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::deterministic_policy;
using bitrl::rl::irl::MaxEntIRL;
using bitrl::rl::irl::MaxEntIRLConfig;
using bitrl::rl::irl::noisy_demonstrations;
using bitrl::rl::irl::optimal_policy;
using bitrl::rl::irl::policy_value;
using bitrl::rl::irl::Preference;
using bitrl::rl::irl::PreferenceReward;
using bitrl::rl::irl::PreferenceRewardConfig;
using bitrl::rl::irl::ranked_pairs;
using bitrl::rl::irl::record_demonstrations;
using bitrl::rl::irl::start_distribution;
using bitrl::rl::irl::TabularBehaviourCloning;

typedef FeatureGridWorld<8, 10> Grid;
typedef Demonstrations<uint_t, uint_t> demos_type;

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

// the grid of max_entropy_irl that none of the demonstrators saw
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
const std::vector<real_t> NOISE = {1.0, 0.8, 0.6, 0.4, 0.2};
const char *TERRAIN[] = {"road", "grass", "water", "goal"};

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

// a policy that takes `actions` and, with probability epsilon, an action at random
DynMat<real_t> noisy_policy(const std::vector<uint_t> &actions, real_t epsilon)
{
    DynMat<real_t> p = deterministic_policy(actions, Grid::N_ACTIONS) * (1.0 - epsilon);
    p.array() += epsilon / static_cast<real_t>(Grid::N_ACTIONS);
    return p;
}

// what a policy is worth under the true reward, from the grid's starts
real_t value_of(const Grid &env, const DynMat<real_t> &policy)
{
    return policy_value(env, policy, env.rewards(), env.start_distribution(), GAMMA,
                        env.max_steps());
}

// the rewards of a grid from a reward of the terrain
DynVec<real_t> rewards_of(const Grid &env, const DynVec<real_t> &terrain)
{
    return (env.features() * terrain.transpose()).transpose();
}

// the reward of each terrain, the reward of its one-hot features
DynVec<real_t> terrain_of(const PreferenceReward &reward)
{
    DynVec<real_t> t(Grid::N_FEATURES);
    for (uint_t k = 0; k < Grid::N_FEATURES; ++k)
    {
        std::vector<real_t> x(Grid::N_FEATURES, 0.0);
        x[k] = 1.0;
        t[k] = reward.reward(x);
    }
    return t;
}

void print_terrain(const char *name, const DynVec<real_t> &t)
{
    std::printf("   %-34s", name);
    for (Eigen::Index k = 0; k < t.size(); ++k)
    {
        std::printf(" %+7.3f", t[k]);
    }
    std::printf("\n");
}

PreferenceReward fit(const Grid &env, const demos_type &demos, const std::vector<real_t> &ranks,
                     uint_t n_pairs, uint_t epochs, const char *name)
{
    const auto to_vector = [&env](uint_t s)
    {
        std::vector<real_t> x(Grid::N_FEATURES);
        for (uint_t k = 0; k < Grid::N_FEATURES; ++k)
        {
            x[k] = env.features()(s, k);
        }
        return x;
    };
    const auto pairs = ranked_pairs(demos, ranks, n_pairs, 20, to_vector, 1);
    const auto test = ranked_pairs(demos, ranks, 500, 20, to_vector, 2);
    PreferenceRewardConfig config;
    config.epochs = epochs;
    PreferenceReward reward(Grid::N_FEATURES, config);
    const auto losses = reward.fit(pairs);
    std::printf("   %s: %lu comparisons of segments of up to 20 steps; loss %.3f after the first "
                "epoch, %.3f after the last;\n   it orders %.0f%% of them and %.0f%% of 500 fresh "
                "ones right\n",
                name, n_pairs, losses.front(), losses.back(), 100.0 * reward.accuracy(pairs),
                100.0 * reward.accuracy(test));
    return reward;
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
    uint_t n_episodes = 5;
    uint_t n_pairs = 1000;
    uint_t epochs = 50;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--episodes")
        {
            n_episodes = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--pairs")
        {
            n_pairs = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--epochs")
        {
            epochs = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    const auto start = std::chrono::steady_clock::now();

    auto env = make_grid(MAP);
    const auto new_grid = make_grid(NEW_GRID);
    const auto expert = greedy_actions(optimal_policy(env, env.rewards(), GAMMA));
    const auto expert_of = [&expert](uint_t s) { return expert[s]; };

    std::printf("1. Five demonstrators: the expert, with each action replaced by a random one with "
                "probability epsilon, %lu episodes each\n",
                n_episodes);
    std::printf("   %8s %12s %22s\n", "epsilon", "its value", "its episodes' reward");
    demos_type demos;
    std::vector<real_t> ranks;
    for (std::size_t d = 0; d < NOISE.size(); ++d)
    {
        const auto episodes = noisy_demonstrations(env, expert_of, NOISE[d], Grid::N_ACTIONS,
                                                   n_episodes, 100 * d, 1000 + d);
        for (uint_t i = 0; i < episodes.size(); ++i)
        {
            demos.add(episodes[i]);
            ranks.push_back(static_cast<real_t>(d));
        }
        std::printf("   %8.1f %12.4f %22.4f\n", NOISE[d],
                    value_of(env, noisy_policy(expert, NOISE[d])), episodes.mean_total_reward());
    }
    const real_t best_demonstrator = value_of(env, noisy_policy(expert, NOISE.back()));
    const real_t expert_value = value_of(env, deterministic_policy(expert, Grid::N_ACTIONS));
    std::printf("   the expert itself, with no noise: %.4f\n", expert_value);

    // how good the best policy of a reward of the terrain is, on both grids
    const auto score = [&](const char *name, const DynVec<real_t> &terrain)
    {
        const auto own = optimal_policy(env, rewards_of(env, terrain), GAMMA);
        const auto other = optimal_policy(new_grid, rewards_of(new_grid, terrain), GAMMA);
        const auto best_new =
            value_of(new_grid, optimal_policy(new_grid, new_grid.rewards(), GAMMA));
        std::printf("   %-34s %10.4f %12.4f %12.4f\n", name, value_of(env, own),
                    expert_value - value_of(env, own), best_new - value_of(new_grid, other));
    };

    std::printf("\n2. T-REX: the demonstrations ranked by their demonstrator\n");
    const auto trex = fit(env, demos, ranks, n_pairs, epochs, "T-REX");
    std::printf("   %-34s    road   grass   water    goal\n", "");
    print_terrain("the reward T-REX recovered", terrain_of(trex));
    print_terrain("the true reward", env.weights());

    std::printf(
        "\n3. D-REX: no ranking given; the best demonstrator's %lu episodes cloned, and the "
        "clone's episodes ranked by the noise added\n",
        n_episodes);
    demos_type best;
    for (uint_t i = 0; i < demos.size(); ++i)
    {
        if (ranks[i] == static_cast<real_t>(NOISE.size() - 1))
        {
            best.add(demos[i]);
        }
    }
    TabularBehaviourCloning clone(env.n_states(), env.n_actions());
    clone.fit(best);
    const auto clone_of = [&clone](uint_t s) { return clone.action(s); };
    const std::vector<real_t> d_noise = {1.0, 0.75, 0.5, 0.25, 0.02};
    demos_type rollouts;
    std::vector<real_t> d_ranks;
    for (std::size_t d = 0; d < d_noise.size(); ++d)
    {
        const auto episodes = noisy_demonstrations(env, clone_of, d_noise[d], Grid::N_ACTIONS,
                                                   n_episodes, 5000 + 100 * d, 7000 + d);
        for (uint_t i = 0; i < episodes.size(); ++i)
        {
            rollouts.add(episodes[i]);
            d_ranks.push_back(static_cast<real_t>(d));
        }
    }
    const auto drex = fit(env, rollouts, d_ranks, n_pairs, epochs, "D-REX");
    std::printf("   %-34s    road   grass   water    goal\n", "");
    print_terrain("the reward D-REX recovered", terrain_of(drex));

    std::printf("\n4. The best policy of each reward, scored by the true reward\n");
    std::printf("   %-34s %10s %12s %12s\n", "", "its value", "EVD", "EVD, new grid");
    score("the true reward", env.weights());
    score("T-REX", terrain_of(trex));
    score("D-REX", terrain_of(drex));
    MaxEntIRLConfig me;
    me.gamma = GAMMA;
    me.horizon = env.max_steps();
    me.l2 = 1.0 / static_cast<real_t>(best.size());
    me.max_iterations = 5000;
    const auto maxent =
        MaxEntIRL(me).fit(env, env.features(), start_distribution(best, env.n_states()), best);
    score("maximum-entropy IRL, the best one's", maxent.weights);
    DynMat<real_t> cloned(env.n_states(), env.n_actions());
    for (uint_t s = 0; s < env.n_states(); ++s)
    {
        cloned.row(s) = clone.probabilities(s);
    }
    std::printf("   %-34s %10.4f %12.4f %12s\n", "the clone of the best one, as it is",
                value_of(env, cloned), expert_value - value_of(env, cloned), "-");
    std::printf("   %-34s %10.4f %12.4f %12s\n", "the best demonstrator", best_demonstrator,
                expert_value - best_demonstrator, "-");

    // episodes for the GIF: the best demonstrator, and the best policies of T-REX's and D-REX's
    // rewards
    record(env, greedy_actions(optimal_policy(env, rewards_of(env, terrain_of(trex)), GAMMA)),
           "trex_policy.csv");
    record(env, greedy_actions(optimal_policy(env, rewards_of(env, terrain_of(drex)), GAMMA)),
           "drex_policy.csv");
    noisy_demonstrations(env, expert_of, NOISE.back(), Grid::N_ACTIONS, 20, 100000, 3)
        .save_csv("best_demonstrator.csv");
    std::ofstream map_file("feature_grid_map.txt");
    for (const auto &row : env.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote best_demonstrator.csv, trex_policy.csv, drex_policy.csv and "
                "feature_grid_map.txt "
                "in %.0f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    return 0;
}
