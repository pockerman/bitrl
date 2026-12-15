// An expert on a grid of terrain, its demonstrations, and what they say about its reward: the
// ground the inverse reinforcement learning examples stand on.
//
// 1. The grid: road, grass, water and a goal, with a reward linear in the terrain.
// 2. The expert: the optimal policy of that reward, by value iteration.
// 3. Its demonstrations: recorded, saved to a CSV file and read back.
// 4. Feature counts: how often the expert, a random policy and a policy that only wants the goal
//    enter each terrain. The return of a linear reward is the weights times the counts.
// 5. Another reward: the policy that only wants the goal, trained on a LearnedReward, takes the
//    short way through the water, and the true reward says what that costs.
//
// Writes expert_demonstrations.csv, goal_only_demonstrations.csv and feature_grid_map.txt, which
// examples/tools/feature_grid_gif.py draws.

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/feature_grid_world.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/rl/algorithms/dp/value_iteration.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/linear_reward.h"

#include <any>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitrl::DynVec;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::irl::FeatureGridWorld;
using bitrl::envs::irl::LearnedReward;
using bitrl::rl::algos::dp::ValueIteration;
using bitrl::rl::algos::dp::ValueIterationConfig;
using bitrl::rl::irl::Demonstrations;
using bitrl::rl::irl::feature_expectations;
using bitrl::rl::irl::LinearReward;
using bitrl::rl::irl::record_demonstrations;

typedef FeatureGridWorld<8, 10> Grid;
typedef Demonstrations<uint_t, uint_t> Demos;

// . road, g grass, w water, S a start (road), G the goal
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

const real_t GAMMA = 0.95;
const char *TERRAIN[] = {"road", "grass", "water", "goal"};
const char ARROWS[] = {'^', '>', 'v', '<'};

// the optimal policy of an environment with known dynamics, by value iteration
template <typename Env> std::vector<uint_t> solve(Env &env)
{
    ValueIterationConfig config;
    config.gamma = GAMMA;
    config.tolerance = 1.0e-10;
    ValueIteration<Env> solver(config);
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

void print_policy(const Grid &env, const std::vector<uint_t> &policy)
{
    for (uint_t r = 0; r < Grid::N_ROWS; ++r)
    {
        std::printf("   ");
        for (uint_t c = 0; c < Grid::N_COLS; ++c)
        {
            const auto s = Grid::state(r, c);
            std::printf(" %c%c", env.cell(s), env.is_terminal(s) ? ' ' : ARROWS[policy[s]]);
        }
        std::printf("\n");
    }
}

struct Summary
{
    real_t reached{0.0};
    real_t steps{0.0};
    real_t mean_return{0.0};
};

Summary summarise(const Grid &env, const Demos &demos)
{
    Summary summary;
    for (const auto &t : demos)
    {
        summary.reached += env.is_terminal(t.states.back()) ? 1.0 : 0.0;
        summary.steps += t.n_steps();
    }
    summary.steps /= demos.size();
    summary.mean_return = demos.mean_total_reward();
    return summary;
}

bool same(const Demos &a, const Demos &b)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (uint_t i = 0; i < a.size(); ++i)
    {
        if (a[i].states != b[i].states || a[i].actions != b[i].actions ||
            a[i].rewards != b[i].rewards)
        {
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 50;
    real_t slip = 0.1;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--demonstrations")
        {
            n_demonstrations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--slip")
        {
            slip = std::strtod(argv[i + 1], nullptr);
        }
    }

    Grid env;
    env.make("v0", {{"map", std::any(MAP)}, {"slip", std::any(slip)}}, {});

    std::printf("1. The grid: . road, g grass, w water, S a start, G the goal\n");
    for (const auto &row : env.map())
    {
        std::printf("    %s\n", row.c_str());
    }
    std::printf("   the reward of entering a cell:");
    for (uint_t k = 0; k < Grid::N_FEATURES; ++k)
    {
        std::printf(" %s %+.2f%s", TERRAIN[k], env.weights()[k],
                    k + 1 < Grid::N_FEATURES ? "," : "");
    }
    std::printf(
        "\n   a move slips to a side with probability %.2f; episodes of at most %lu steps\n\n",
        env.slip(), env.max_steps());

    std::printf("2. The expert: value iteration on the true reward, discount %.2f\n", GAMMA);
    const auto expert = solve(env);
    print_policy(env, expert);
    std::printf("\n");

    std::printf("3. %lu demonstrations of the expert\n", n_demonstrations);
    const auto expert_demos = record_demonstrations(
        env, [&expert](uint_t s) { return expert[s]; }, n_demonstrations);
    expert_demos.save_csv("expert_demonstrations.csv");
    const auto read_back = Demos::load_csv("expert_demonstrations.csv");
    const auto e = summarise(env, expert_demos);
    std::printf("   %lu steps in all, %.1f an episode; %.0f of %lu reach the goal\n",
                expert_demos.n_steps(), e.steps, e.reached, expert_demos.size());
    std::printf("   saved to expert_demonstrations.csv and read back: %s\n\n",
                same(expert_demos, read_back) ? "the same" : "DIFFERENT");

    // a policy that moves at random, and one trained on a reward that only wants the goal
    std::mt19937_64 rng(3);
    std::uniform_int_distribution<uint_t> any_action(0, Grid::N_ACTIONS - 1);
    const auto random_demos = record_demonstrations(
        env, [&](uint_t) { return any_action(rng); }, n_demonstrations);

    LinearReward goal_only(DynVec<real_t>::Zero(Grid::N_FEATURES));
    {
        DynVec<real_t> w = DynVec<real_t>::Zero(Grid::N_FEATURES);
        w[Grid::GOAL] = 1.0;
        goal_only.set_weights(w);
    }
    const auto &features = env.features();
    LearnedReward wants_the_goal(env,
                                 [&](uint_t s_next) { return goal_only(features.row(s_next)); });
    const auto goal_policy = solve(wants_the_goal);
    const auto goal_demos = record_demonstrations(
        env, [&goal_policy](uint_t s) { return goal_policy[s]; }, n_demonstrations);
    goal_demos.save_csv("goal_only_demonstrations.csv");

    std::printf("4. Feature counts: the cells of each terrain entered in an episode, on average\n");
    std::printf("   %-22s %7s %7s %7s %7s   %8s   %10s\n", "policy", "road", "grass", "water",
                "goal", "w . mu", "return");
    struct Row
    {
        const char *name;
        const Demos *demos;
    };
    const Row rows[] = {{"the expert", &expert_demos},
                        {"moves at random", &random_demos},
                        {"only wants the goal", &goal_demos}};
    for (const auto &row : rows)
    {
        // undiscounted counts: w . mu is then the mean return
        const auto mu = feature_expectations(*row.demos, features, 1.0);
        std::printf("   %-22s %7.2f %7.2f %7.2f %7.2f   %+8.3f   %+10.3f\n", row.name, mu[0], mu[1],
                    mu[2], mu[3], env.weights().dot(mu), row.demos->mean_total_reward());
    }
    std::printf("\n");

    std::printf("5. The policy that only wants the goal, reward goal +1 and nothing else\n");
    print_policy(env, goal_policy);
    const auto g = summarise(env, goal_demos);
    std::printf("   %.1f steps an episode against the expert's %.1f, and a true return of %+.3f "
                "against %+.3f\n",
                g.steps, e.steps, g.mean_return, e.mean_return);
    std::printf("   the same goal, another reward: the weights decide the way. Inverse RL finds\n"
                "   them from the demonstrations alone.\n");

    std::ofstream map_file("feature_grid_map.txt");
    for (const auto &row : env.map())
    {
        map_file << row << "\n";
    }
    std::printf("\n   wrote expert_demonstrations.csv, goal_only_demonstrations.csv and "
                "feature_grid_map.txt\n");
    return 0;
}
