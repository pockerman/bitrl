// Adversarial inverse RL (Fu, Luo and Levine, 2018) on the warehouse robot: the reward of a
// scripted controller recovered from its demonstrations, and a new policy trained on it by PPO.
//
// The robot is told its pose, as the first agent of warehouse_robot is. The expert is a script
// that steers down the warehouse's distance field to the goal. AIRL learns, with PPO as its
// policy, a reward g of where the robot is, and a shaping term h of its pose. Then fresh PPO
// agents are trained on g alone, and on g with the shaping h, never having seen the expert or the
// warehouse's reward.
//
// 1. The expert and its demonstrations.
// 2. Training: PPO on the warehouse's reward, with and without its shaping by the distance to
//    the goal; AIRL; and PPO on the reward AIRL recovered, alone and with AIRL's shaping.
// 3. From 100 starts none of them trained on: how often each reaches the goal, and how fast.
// 4. The reward AIRL recovered, and its shaping, against the distance to the goal.
//
// The 20 demonstrations cover only part of the floor, and the discriminator learns g and h only
// where the expert and the policy go. More demonstrations, from more starts, may well give a
// better reward and a better agent trained on it; try --demonstrations.
//
// Writes warehouse_map.csv, expert.csv, learned_reward.csv (the first test episode of the
// expert and of PPO on g with AIRL's shaping, for examples/tools/warehouse_robot_gif.py) and
// reward_map.csv, g and h on a grid of the floor.
//
// Usage: airl_warehouse [--demonstrations 20] [--iterations 1000] [--tests 100]

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/envs/pomdp/warehouse_robot.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"
#include "bitrl/rl/algorithms/pg/recurrent_ppo.h"
#include "bitrl/rl/irl/airl.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <torch/torch.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::torch_tensor_t;
using bitrl::uint_t;
using bitrl::envs::irl::LearnedReward;
using bitrl::envs::pomdp::ObservationWrapper;
using bitrl::envs::pomdp::WarehouseRobot;
using bitrl::rl::irl::AIRLDiscriminator;
using bitrl::rl::irl::AIRLDiscriminatorConfig;
using bitrl::rl::irl::AIRLReward;
using bitrl::rl::irl::LogProbFn;
using bitrl::rl::irl::record_demonstrations;
using namespace bitrl::rl::algos::pg;

const real_t PI = 3.14159265358979323846;
const uint_t N_ENVS = 8;
const real_t LR = 1.0e-3;
const uint_t TEST_SEED = 1000000;

typedef std::vector<real_t> Observation;

WarehouseRobot made()
{
    WarehouseRobot env;
    env.make("v1", {}, {});
    return env;
}

// The pose the robot is told, [x / 8, y / 5, cos yaw, sin yaw], and the beams, as in
// warehouse_robot
class TruePose final : public ObservationWrapper<TruePose, WarehouseRobot, Observation>
{
  public:
    typedef ObservationWrapper<TruePose, WarehouseRobot, Observation> base_type;
    TruePose() : base_type(made()) {}

  private:
    friend base_type;
    Observation begin_episode_(const Observation &inner, std::optional<uint_t>)
    {
        return observe_(inner);
    }
    Observation observe_(const Observation &inner) const
    {
        const auto s = this->env().hidden_state();
        Observation o{s[0] / 8.0, s[1] / 5.0, std::cos(s[2]), std::sin(s[2])};
        o.insert(o.end(), inner.begin(), inner.begin() + WarehouseRobot::N_BEAMS);
        return o;
    }
};

// The expert: head for the nearby point, 0.3 m away along a clear way, that is nearest the goal on
// the free floor; drive when the robot faces within half a turn of it, turn towards it otherwise
class Expert
{
  public:
    Expert() : map_(made()) {}

    uint_t operator()(const Observation &o) const
    {
        const real_t x = o[0] * 8.0, y = o[1] * 5.0, yaw = std::atan2(o[3], o[2]);
        real_t best = std::numeric_limits<real_t>::max();
        real_t heading = yaw;
        for (int k = 0; k < 36; ++k)
        {
            const real_t a = 2.0 * PI * k / 36.0;
            const real_t px = x + 0.3 * std::cos(a), py = y + 0.3 * std::sin(a);
            // the way there must be clear, with 5 cm to spare, as in the distance field
            const real_t clearance = map_.world().robot_radius() + 0.05;
            bool clear = true;
            for (const real_t r : {0.1, 0.2, 0.3})
            {
                clear = clear &&
                        map_.world().is_free({x + r * std::cos(a), y + r * std::sin(a)}, clearance);
            }
            if (!clear)
            {
                continue;
            }
            const real_t d = map_.distance_to_goal(px, py);
            if (d < best)
            {
                best = d;
                heading = a;
            }
        }
        const real_t diff = std::remainder(heading - yaw, 2.0 * PI);
        if (std::abs(diff) <= 0.5 * map_.turn())
        {
            return WarehouseRobot::FORWARD;
        }
        return diff > 0.0 ? WarehouseRobot::LEFT : WarehouseRobot::RIGHT;
    }

  private:
    WarehouseRobot map_;
};

RecurrentPPOConfig ppo_config()
{
    RecurrentPPOConfig c;
    c.n_steps = 128;
    c.seq_len = 32;
    c.n_epochs = 4;
    c.n_minibatches = 4;
    c.gamma = 0.99;
    c.gae_lambda = 0.95;
    c.entropy_coef = 0.01;
    return c;
}

RecurrentActorCritic new_model(uint_t seed)
{
    torch::manual_seed(seed);
    return RecurrentActorCritic(16, 3, 64, MemoryCell::NONE);
}

// the log-probabilities of the actions of a feed-forward model
LogProbFn log_prob_of(RecurrentActorCritic &model)
{
    return [model](const torch_tensor_t &states, const torch_tensor_t &actions) mutable
    {
        const auto n = states.size(0);
        auto [logits, value, memory] =
            model->step(states, torch::ones({n}), model->initial_memory(static_cast<uint_t>(n)));
        return torch::log_softmax(logits, -1).gather(1, actions.view({-1, 1})).squeeze(1);
    };
}

uint_t greedy(RecurrentActorCritic &model, const Observation &o)
{
    torch::NoGradGuard no_grad;
    auto obs = torch::empty({1, static_cast<int64_t>(o.size())});
    for (std::size_t i = 0; i < o.size(); ++i)
    {
        obs[0][i] = static_cast<float>(o[i]);
    }
    auto [logits, value, memory] = model->step(obs, torch::ones({1}), model->initial_memory(1));
    return static_cast<uint_t>(logits.argmax(-1).item<int64_t>());
}

// train for n iterations, with `after` called after every iteration
template <typename Env>
void train(RecurrentActorCritic &model, std::vector<Env> &envs, uint_t n_iterations,
           const char *name, const std::function<void(uint_t)> &after = {})
{
    torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(LR));
    RecurrentPPO<Env> ppo(ppo_config(), model, optimizer);
    std::printf("   %s\n", name);
    const auto start = std::chrono::steady_clock::now();
    for (uint_t i = 0; i < n_iterations; ++i)
    {
        const auto stats = ppo.iterate(envs);
        if (after)
        {
            after(i);
        }
        if ((i + 1) % 100 == 0 || i + 1 == n_iterations)
        {
            std::printf("      iteration %4lu: %3lu episodes, mean %6.1f steps\n", i + 1,
                        stats.n_episodes, stats.mean_length);
        }
    }
    std::printf("      in %.1f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
}

struct TestScore
{
    uint_t reached{0};
    real_t steps{0.0};
};

// test episodes of a policy, from starts none of the agents trained on; the first goes to `csv`
TestScore test(const std::function<uint_t(const Observation &)> &policy, uint_t n_tests,
               const std::string &csv)
{
    TestScore score;
    uint_t steps_reached = 0;
    for (uint_t i = 0; i < n_tests; ++i)
    {
        TruePose env;
        auto step = env.reset(TEST_SEED + i);
        std::ofstream out;
        if (i == 0 && !csv.empty())
        {
            out.open(csv);
            out << "step,kind,x,y,yaw\n";
        }
        const auto record = [&](uint_t n)
        {
            if (out.is_open())
            {
                const auto s = env.hidden_state();
                out << n << ",pose," << s[0] << "," << s[1] << "," << s[2] << "\n";
            }
        };
        record(0);
        uint_t n = 0;
        bool reached = false;
        while (!step.done())
        {
            step = env.step(policy(step.observation()));
            ++n;
            record(n);
            reached = std::any_cast<bool>(step.info().at("reached"));
        }
        if (reached)
        {
            ++score.reached;
            steps_reached += n;
        }
    }
    score.steps = score.reached > 0 ? static_cast<real_t>(steps_reached) / score.reached : 0.0;
    return score;
}

void print_test(const char *name, const TestScore &s, uint_t n_tests)
{
    std::printf("   %-36s %4lu of %lu   %6.1f\n", name, s.reached, n_tests, s.steps);
}

void write_map()
{
    const auto env = made();
    const auto &world = env.world();
    std::ofstream map("warehouse_map.csv");
    map << "kind,x0,y0,x1,y1\n";
    map << "floor,0,0," << world.width() << "," << world.height() << "\n";
    for (const auto &b : world.obstacles())
    {
        map << "box," << b.x0 << "," << b.y0 << "," << b.x1 << "," << b.y1 << "\n";
    }
    map << "goal," << world.goal()[0] << "," << world.goal()[1] << "," << env.goal_radius()
        << ",0\n";
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 20;
    uint_t iterations = 1000;
    uint_t n_tests = 100;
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
        else if (option == "--tests")
        {
            n_tests = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    torch::set_num_threads(1);
    write_map();

    // ------------------------------------------------------------------ the expert
    const Expert expert;
    TruePose demo_env;
    const auto demos = record_demonstrations(demo_env, expert, n_demonstrations, 0);
    const auto max_steps = made().max_steps();
    uint_t reached = 0;
    for (const auto &t : demos)
    {
        reached += t.n_steps() < max_steps ? 1 : 0;
    }
    std::printf("1. The expert: %lu demonstrations, %lu steps; %lu reach the goal\n\n",
                n_demonstrations, demos.n_steps(), reached);

    // ------------------------------------------------------------------ training
    std::printf("2. Training: %lu iterations of 128 steps in each of %lu robots\n", iterations,
                N_ENVS);

    // PPO on the warehouse's own reward
    auto ppo_model = new_model(1);
    {
        std::vector<TruePose> envs(N_ENVS);
        train(ppo_model, envs, iterations, "PPO, the warehouse's reward");
    }

    // PPO on the warehouse's reward without its shaping by the distance: what is left when the
    // shaping is taken away, as AIRL's g is meant to be
    auto unshaped_model = new_model(1);
    {
        const auto r = [](const Observation &s, uint_t a, const Observation &s_next, bool terminal)
        {
            real_t reward = -0.01;
            if (a == WarehouseRobot::FORWARD && s[0] == s_next[0] && s[1] == s_next[1])
            {
                reward -= 0.1;
            }
            return terminal ? reward + 1.0 : reward;
        };
        typedef LearnedReward<TruePose, decltype(r)> env_type;
        std::vector<env_type> envs;
        for (uint_t i = 0; i < N_ENVS; ++i)
        {
            envs.emplace_back(TruePose(), r);
        }
        train(unshaped_model, envs, iterations, "PPO, that reward without its shaping");
    }
    // AIRL: PPO on the discriminator's reward, the discriminator on the steps PPO took
    auto airl_model = new_model(1);
    AIRLDiscriminatorConfig d_config;
    d_config.gamma = ppo_config().gamma;
    d_config.inputs = {0, 1};               // g reads where the robot is, x / 8 and y / 5
    d_config.shaping_inputs = {0, 1, 2, 3}; // h its pose: where it is and its heading
    d_config.seed = 2;
    AIRLDiscriminator discriminator(demos, 16, 3, d_config,
                                    [max_steps](const auto &t) { return t.n_steps() < max_steps; });
    const auto log_prob = log_prob_of(airl_model);
    AIRLReward airl_reward(discriminator, log_prob);
    {
        typedef LearnedReward<TruePose, AIRLReward> env_type;
        std::vector<env_type> envs;
        for (uint_t i = 0; i < N_ENVS; ++i)
        {
            envs.emplace_back(TruePose(), airl_reward);
        }
        train(airl_model, envs, iterations, "AIRL",
              [&](uint_t)
              {
                  discriminator.update(airl_reward.steps(), log_prob);
                  airl_reward.clear();
              });
    }

    // PPO on the reward AIRL recovered, g of the cell entered, and nothing else
    auto learned_model = new_model(1);
    {
        const auto g = [&discriminator](const Observation &s_next)
        { return discriminator.reward(s_next); };
        typedef LearnedReward<TruePose, decltype(g)> env_type;
        std::vector<env_type> envs;
        for (uint_t i = 0; i < N_ENVS; ++i)
        {
            envs.emplace_back(TruePose(), g);
        }
        train(learned_model, envs, iterations, "PPO, AIRL's reward g");
    }

    // PPO on g with AIRL's own shaping, f(s, a, s') = g(s') + gamma h(s') - h(s): shaping by a
    // potential leaves the best policy of g as it was, and tells the agent which way to go
    auto shaped_model = new_model(1);
    {
        const auto f =
            [&discriminator](const Observation &s, uint_t, const Observation &s_next, bool terminal)
        { return discriminator.f(s, s_next, terminal); };
        typedef LearnedReward<TruePose, decltype(f)> env_type;
        std::vector<env_type> envs;
        for (uint_t i = 0; i < N_ENVS; ++i)
        {
            envs.emplace_back(TruePose(), f);
        }
        train(shaped_model, envs, iterations, "PPO, g with AIRL's shaping h");
    }

    std::printf("\n");

    // ------------------------------------------------------------------ tests
    std::printf("3. From %lu starts none of them trained on, the greedy policy\n", n_tests);
    std::printf("   %-36s %13s   %6s\n", "", "reached", "steps");
    print_test("the expert", test(expert, n_tests, "expert.csv"), n_tests);
    print_test("PPO, the warehouse's reward",
               test([&](const Observation &o) { return greedy(ppo_model, o); }, n_tests, ""),
               n_tests);
    print_test("PPO, that reward without its shaping",
               test([&](const Observation &o) { return greedy(unshaped_model, o); }, n_tests, ""),
               n_tests);
    print_test("AIRL's policy",
               test([&](const Observation &o) { return greedy(airl_model, o); }, n_tests, ""),
               n_tests);
    print_test("PPO, AIRL's reward g",
               test([&](const Observation &o) { return greedy(learned_model, o); }, n_tests, ""),
               n_tests);
    print_test("PPO, g with AIRL's shaping h",
               test([&](const Observation &o) { return greedy(shaped_model, o); }, n_tests,
                    "learned_reward.csv"),
               n_tests);
    std::printf("   steps: the mean steps of the episodes that reached the goal\n\n");

    // ------------------------------------------------------------------ the reward
    std::printf("4. The reward AIRL recovered, g, and its shaping, h, on a grid of 0.1 m of the "
                "free floor\n");
    {
        const auto env = made();
        std::ofstream map("reward_map.csv");
        map << "x,y,g,distance,h\n";
        std::vector<real_t> gs, ds, hs;
        for (real_t x = 0.05; x < env.world().width(); x += 0.1)
        {
            for (real_t y = 0.05; y < env.world().height(); y += 0.1)
            {
                if (!env.world().is_free({x, y}))
                {
                    continue;
                }
                // a cell the robot cannot reach has a distance of a million metres
                const auto d = env.distance_to_goal(x, y);
                if (!(d < 1.0e5))
                {
                    continue;
                }
                const Observation s{x / 8.0, y / 5.0, 1.0, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                const auto g = discriminator.reward(s);
                map << x << "," << y << "," << g << "," << d << "," << discriminator.shaping(s)
                    << "\n";
                gs.push_back(g);
                hs.push_back(discriminator.shaping(s));
                ds.push_back(d);
            }
        }
        // the correlation with the distance to the goal, which the true reward pays to cut
        const auto correlation = [&ds](const std::vector<real_t> &v)
        {
            const auto n = static_cast<real_t>(v.size());
            real_t mv = 0.0, md = 0.0;
            for (std::size_t i = 0; i < v.size(); ++i)
            {
                mv += v[i] / n;
                md += ds[i] / n;
            }
            real_t svd = 0.0, svv = 0.0, sdd = 0.0;
            for (std::size_t i = 0; i < v.size(); ++i)
            {
                svd += (v[i] - mv) * (ds[i] - md);
                svv += (v[i] - mv) * (v[i] - mv);
                sdd += (ds[i] - md) * (ds[i] - md);
            }
            return svd / std::sqrt(svv * sdd);
        };
        std::printf(
            "   %lu cells the robot can reach; correlation with the distance to the goal: g %.2f, "
            "h %.2f (facing east)\n",
            gs.size(), correlation(gs), correlation(hs));
        std::printf("   g at the start of a demonstration %+.3f, at the goal %+.3f\n",
                    discriminator.reward(demos[0].states.front()),
                    discriminator.reward(demos[0].states.back()));
    }
    std::printf(
        "\n   wrote warehouse_map.csv, expert.csv, learned_reward.csv and reward_map.csv\n");
    return 0;
}
