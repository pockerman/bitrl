// Learning from preferences while the policy learns (Christiano et al., 2017), on CartPole with
// bitrl's PPO: a labeller who wants the pole up and the cart near the centre, and never says so,
// only which of two pieces of behaviour it prefers.
//
// 1. The labeller's hidden reward, and what PPO on CartPole's own reward does about the cart.
// 2. Training for the same number of episodes: PPO on CartPole's own reward; PPO on the labeller's
//    hidden reward itself, the best that learning it could give; and PPO on a reward learned from
//    the labeller's comparisons of segments of PPO's own episodes, the pairs to ask about chosen by
//    an ensemble of three reward models.
// 3. What the learned reward says about the cart and the pole.
//
// Writes ppo_episode.csv and preferences_episode.csv, one test episode of each greedy policy, for
// examples/tools/cart_pole_gif.py.
//
// Usage: preferences_cartpole [--episodes 600] [--labels 10]

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/maths/statistics/distributions/torch_categorical.h"
#include "bitrl/rl/algorithms/pg/ppo.h"
#include "bitrl/rl/algorithms/pg/ppo_config.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/preferences.h"

#include <torch/torch.h>

#include <algorithm>
#include <any>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <tuple>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::torch_tensor_t;
using bitrl::uint_t;
using bitrl::envs::classic_control::CartPole;
using bitrl::envs::irl::LearnedReward;
using bitrl::maths::stats::TorchCategorical;
using bitrl::rl::irl::Preference;
using bitrl::rl::irl::PreferenceEnsemble;
using bitrl::rl::irl::PreferenceRewardConfig;
using bitrl::rl::irl::record_demonstrations;

typedef std::vector<real_t> PoleState;

const uint_t MAX_STEPS = 500;
const uint_t EPISODES_PER_UPDATE = 5;
const uint_t SEGMENT = 25;
const uint_t TEST_EPISODES = 20;
const uint_t TEST_SEED = 50000;
const real_t PUSHES = 0.25;

// what the labeller wants of a state entered: the pole up, which the end of the episode takes
// away, and the cart near the centre
real_t hidden_reward(const PoleState &s) { return 1.0 - (s[0] / 2.4) * (s[0] / 2.4); }

real_t hidden_return(const std::vector<PoleState> &segment)
{
    real_t total = 0.0;
    for (const auto &s : segment)
    {
        total += hidden_reward(s);
    }
    return total;
}

torch_tensor_t to_tensor(const PoleState &state)
{
    return torch::tensor(state, torch::dtype(torch::kFloat32));
}

// the actor and the critic of ppo_cartpole
struct ActorImpl : torch::nn::Module
{
    ActorImpl()
        : fc1(register_module("fc1", torch::nn::Linear(4, 64))),
          fc2(register_module("fc2", torch::nn::Linear(64, 64))),
          logits(register_module("logits", torch::nn::Linear(64, 2)))
    {
    }

    torch_tensor_t forward(torch_tensor_t states)
    {
        return logits->forward(torch::tanh(fc2->forward(torch::tanh(fc1->forward(states)))));
    }

    std::tuple<uint_t, torch_tensor_t> act(const PoleState &state)
    {
        TorchCategorical distribution(forward(to_tensor(state)), /*from logits*/ true);
        const auto action = distribution.sample();
        return {static_cast<uint_t>(action.item<int64_t>()),
                distribution.log_prob(action).detach()};
    }

    std::tuple<torch_tensor_t, torch_tensor_t, torch_tensor_t> evaluate(torch_tensor_t states,
                                                                        torch_tensor_t actions)
    {
        const auto out = forward(states);
        TorchCategorical distribution(out, /*from logits*/ true);
        return {distribution.log_prob(actions.view({-1})), distribution.entropy().mean(), out};
    }

    uint_t greedy(const PoleState &state)
    {
        torch::NoGradGuard no_grad;
        return static_cast<uint_t>(forward(to_tensor(state)).argmax().item<int64_t>());
    }

    torch::nn::Linear fc1;
    torch::nn::Linear fc2;
    torch::nn::Linear logits;
};
TORCH_MODULE(Actor);

struct CriticImpl : torch::nn::Module
{
    CriticImpl()
        : fc1(register_module("fc1", torch::nn::Linear(4, 64))),
          fc2(register_module("fc2", torch::nn::Linear(64, 64))),
          value(register_module("value", torch::nn::Linear(64, 1)))
    {
    }

    torch_tensor_t forward(torch_tensor_t states)
    {
        return value->forward(torch::tanh(fc2->forward(torch::tanh(fc1->forward(states)))));
    }

    torch_tensor_t evaluate(const PoleState &state)
    {
        torch::NoGradGuard no_grad;
        return forward(to_tensor(state));
    }

    torch::nn::Linear fc1;
    torch::nn::Linear fc2;
    torch::nn::Linear value;
};
TORCH_MODULE(Critic);

CartPole make_pole(uint_t seed)
{
    CartPole pole;
    pole.make("v1", {{"max_steps", std::any(MAX_STEPS)}}, {{"seed", std::any(seed)}});
    return pole;
}

// how a policy does in TEST_EPISODES episodes in which a share PUSHES of its actions is replaced
// by a random push, the same starts and pushes for every policy
struct Score
{
    real_t steps{0.0};
    real_t cart{0.0};
    real_t hidden{0.0};
};

Score score(const std::function<uint_t(const PoleState &)> &policy)
{
    auto pole = make_pole(TEST_SEED);
    std::mt19937_64 rng(11);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    const auto pushed = [&](const PoleState &s) -> uint_t
    {
        const auto u = uniform(rng);
        const auto push = uniform(rng) < 0.5 ? 0u : 1u;
        return u < PUSHES ? push : policy(s);
    };
    const auto episodes = record_demonstrations(pole, pushed, TEST_EPISODES, TEST_SEED);
    Score result;
    uint_t steps = 0;
    for (const auto &t : episodes)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            result.cart += std::abs(t.states[i + 1][0]);
            result.hidden += hidden_reward(t.states[i + 1]);
            ++steps;
        }
    }
    result.steps = static_cast<real_t>(steps) / TEST_EPISODES;
    result.cart /= static_cast<real_t>(steps);
    result.hidden /= static_cast<real_t>(TEST_EPISODES);
    return result;
}

struct Optimisers
{
    std::unique_ptr<torch::optim::Optimizer> actor;
    std::unique_ptr<torch::optim::Optimizer> critic;
};

Optimisers optimisers_of(Actor &actor, Critic &critic)
{
    return {std::make_unique<torch::optim::Adam>(actor->parameters(),
                                                 torch::optim::AdamOptions(1.0e-3)),
            std::make_unique<torch::optim::Adam>(critic->parameters(),
                                                 torch::optim::AdamOptions(1.0e-3))};
}

bitrl::rl::algos::pg::PPOConfig ppo_config(uint_t episodes)
{
    bitrl::rl::algos::pg::PPOConfig config;
    config.n_episodes = episodes;
    config.max_itrs_per_episode = MAX_STEPS;
    config.gamma = 0.99;
    config.clip_epsilon = 0.2;
    config.max_passes_over_batch = 4;
    config.normalize_advantages = true;
    return config;
}

struct Run
{
    std::vector<uint_t> at;
    std::vector<Score> scores;
    uint_t labels{0};
};

bool measured(uint_t episode, uint_t episodes) { return episode % 100 == 0 || episode == episodes; }

// PPO on a reward of the state entered, `reward`, or on CartPole's own when it is empty
template <typename RewardFn>
Run train(uint_t episodes, RewardFn reward, Actor &actor,
          const std::function<void(uint_t)> &after_episode = {})
{
    torch::manual_seed(1);
    actor = Actor();
    Critic critic;
    auto opt = optimisers_of(actor, critic);
    typedef LearnedReward<CartPole, RewardFn> env_type;
    env_type env(make_pole(1), reward);
    bitrl::rl::algos::pg::PPOSolver<env_type, Actor, Critic> solver(ppo_config(episodes), actor,
                                                                    critic, opt.actor, opt.critic);
    solver.actions_before_training_begins(env);
    Run run;
    for (uint_t e = 0; e <= episodes; ++e)
    {
        if (measured(e, episodes))
        {
            run.at.push_back(e);
            run.scores.push_back(score([&actor](const PoleState &s) { return actor->greedy(s); }));
        }
        if (e == episodes)
        {
            break;
        }
        solver.on_training_episode(env, e);
        if (after_episode)
        {
            after_episode(e);
        }
    }
    return run;
}

// the states the episodes entered, as the learned reward sees them, one list an episode: a step
// whose state is not the last one entered starts a new episode
struct Recorder
{
    std::vector<std::vector<PoleState>> episodes;
    PoleState last;

    void add(const PoleState &state, const PoleState &next)
    {
        if (episodes.empty() || state != last)
        {
            episodes.emplace_back();
        }
        episodes.back().push_back(next);
        last = next;
    }
};

// the reward PPO sees: the ensemble's, divided by its spread over the states of the last episodes.
// It is not centred, because on CartPole the sign of the reward is what makes staying up worth it
struct LearnedPreferenceReward
{
    std::shared_ptr<PreferenceEnsemble> ensemble;
    std::shared_ptr<Recorder> recorder;
    std::shared_ptr<real_t> scale;

    real_t operator()(const PoleState &state, uint_t, const PoleState &next) const
    {
        recorder->add(state, next);
        return ensemble->reward(next) / *scale;
    }
};

// a segment of up to SEGMENT states of an episode, starting anywhere a whole one fits
std::vector<PoleState> segment_of(const std::vector<PoleState> &episode, std::mt19937_64 &rng)
{
    const auto n = std::min<std::size_t>(SEGMENT, episode.size());
    std::uniform_int_distribution<std::size_t> start(0, episode.size() - n);
    const auto b = start(rng);
    return {episode.begin() + static_cast<std::ptrdiff_t>(b),
            episode.begin() + static_cast<std::ptrdiff_t>(b + n)};
}

void write_episode(const std::function<uint_t(const PoleState &)> &policy, const std::string &file)
{
    auto test = make_pole(TEST_SEED);
    std::ofstream out(file);
    out << "t,x,theta,force\n";
    auto time_step = test.reset(TEST_SEED);
    real_t t = 0.0;
    for (uint_t step = 0; step < MAX_STEPS && !time_step.done(); ++step)
    {
        const auto &s = time_step.observation();
        const auto action = policy(s);
        out << t << "," << s[0] << "," << s[2] << "," << (action == 1 ? 10.0 : -10.0) << "\n";
        time_step = test.step(action);
        t += 0.02;
    }
}

} // namespace

int main(int argc, char **argv)
{
    uint_t episodes = 600;
    uint_t labels_per_update = 10;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--episodes")
        {
            episodes = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--labels")
        {
            labels_per_update = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    torch::set_num_threads(1);
    const auto start = std::chrono::steady_clock::now();

    std::printf("1. The labeller prefers the segment with the larger sum of 1 - (x / 2.4)^2 over "
                "the states it entered:\n   the pole up, which ending the episode takes away, "
                "and the cart near the centre, x = 0\n\n");

    std::printf("2. Training for %lu episodes; the greedy policy every 100, in %lu test episodes "
                "with %.0f%% of its actions\n   replaced by random pushes\n",
                episodes, TEST_EPISODES, 100.0 * PUSHES);
    Actor ppo_actor{nullptr}, hidden_actor{nullptr}, pref_actor{nullptr};
    const auto ppo = train(
        episodes, [](const PoleState &) { return 1.0; }, ppo_actor);
    const auto hidden = train(
        episodes, [](const PoleState &s) { return hidden_reward(s); }, hidden_actor);

    // learning from preferences: every EPISODES_PER_UPDATE episodes, segments of the new
    // episodes, 4 candidate pairs for every label asked, the most disputed labelled
    PreferenceRewardConfig config;
    config.hidden = {32};
    config.epochs = 3;
    config.learning_rate = 1.0e-3;
    auto ensemble = std::make_shared<PreferenceEnsemble>(4, 3, config);
    auto recorder = std::make_shared<Recorder>();
    auto scale = std::make_shared<real_t>(1.0);
    std::vector<Preference> labelled;
    std::mt19937_64 rng(5);
    uint_t asked = 0;
    const auto update = [&](uint_t e)
    {
        if ((e + 1) % EPISODES_PER_UPDATE != 0)
        {
            return;
        }
        const auto &eps = recorder->episodes;
        std::uniform_int_distribution<std::size_t> pick(0, eps.size() - 1);
        std::vector<Preference> candidates;
        for (uint_t k = 0; k < 4 * labels_per_update; ++k)
        {
            Preference p;
            p.first = segment_of(eps[pick(rng)], rng);
            p.second = segment_of(eps[pick(rng)], rng);
            candidates.push_back(std::move(p));
        }
        for (auto p : ensemble->most_disputed(candidates, labels_per_update))
        {
            const auto r1 = hidden_return(p.first);
            const auto r2 = hidden_return(p.second);
            p.label = r1 > r2 ? 1.0 : (r1 < r2 ? 0.0 : 0.5);
            labelled.push_back(std::move(p));
            ++asked;
        }
        ensemble->fit(labelled);
        // the spread of the reward over the states of these episodes
        real_t sum = 0.0;
        real_t sum2 = 0.0;
        uint_t n = 0;
        for (const auto &episode : eps)
        {
            for (const auto &s : episode)
            {
                const auto r = ensemble->reward(s);
                sum += r;
                sum2 += r * r;
                ++n;
            }
        }
        const auto mean = sum / static_cast<real_t>(n);
        *scale =
            std::max(1.0e-3, std::sqrt(std::max(0.0, sum2 / static_cast<real_t>(n) - mean * mean)));
        recorder->episodes.clear();
    };
    auto pref =
        train(episodes, LearnedPreferenceReward{ensemble, recorder, scale}, pref_actor, update);
    pref.labels = asked;

    std::printf("   %8s   %-23s %-23s %-23s\n", "", "PPO, CartPole's reward", "PPO, hidden reward",
                "PPO, preferences");
    std::printf("   %8s   %6s %7s %8s  %6s %7s %8s  %6s %7s %8s\n", "episode", "steps", "|cart|",
                "hidden", "steps", "|cart|", "hidden", "steps", "|cart|", "hidden");
    for (std::size_t k = 0; k < ppo.at.size(); ++k)
    {
        std::printf("   %8lu", ppo.at[k]);
        for (const Run *run : std::initializer_list<const Run *>{&ppo, &hidden, &pref})
        {
            const auto &s = run->scores[k];
            std::printf("   %6.1f %7.3f %8.1f", s.steps, s.cart, s.hidden);
        }
        std::printf("\n");
    }
    std::printf(
        "   steps: how long the pole stays up, of %lu; |cart|: how far the cart is from the "
        "centre, on average;\n   hidden: the labeller's return of an episode\n",
        MAX_STEPS);
    std::printf("   the labeller was asked about %lu pairs\n", pref.labels);

    std::printf("\n3. The learned reward, divided by its spread, as PPO saw it at the end\n");
    std::printf("   %-28s %8s %8s %8s %8s %8s\n", "cart position x", "-2.0", "-1.0", "0.0", "1.0",
                "2.0");
    for (const real_t theta : {0.0, 0.1, -0.1})
    {
        char name[64];
        std::snprintf(name, sizeof(name), "pole at %+.1f rad, still", theta);
        std::printf("   %-28s", name);
        for (const real_t x : {-2.0, -1.0, 0.0, 1.0, 2.0})
        {
            std::printf(" %8.3f", ensemble->reward({x, 0.0, theta, 0.0}) / *scale);
        }
        std::printf("\n");
    }

    write_episode([&](const PoleState &s) { return ppo_actor->greedy(s); }, "ppo_episode.csv");
    write_episode([&](const PoleState &s) { return pref_actor->greedy(s); },
                  "preferences_episode.csv");
    std::printf("\n   wrote ppo_episode.csv and preferences_episode.csv in %.0f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    return 0;
}
