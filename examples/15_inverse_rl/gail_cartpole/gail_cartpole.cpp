// Generative adversarial imitation learning (Ho and Ermon, 2016) on CartPole, with bitrl's PPO.
//
// A discriminator learns to tell the expert's state-action pairs from the policy's, and PPO trains
// the policy on the discriminator's reward, in an environment whose reward LearnedReward replaces.
// The policy never sees CartPole's reward.
//
// 1. The scripted expert of behaviour_cloning and its demonstrations.
// 2. Five policies trained for the same number of episodes, measured as they train: PPO on
//    CartPole's own reward; GAIL with its usual reward -log(1 - D), which is always positive; GAIL
//    with the logit of D, which is not; GAIL with the logit of D and an absorbing state after the
//    pole falls (Kostrikov et al., 2019), so that falling is not worth 0; and, for scale, behaviour
//    cloning of the same demonstrations. Each is measured by how long its greedy policy keeps the
//    pole up, how often it takes the expert's action in the states it visits, and how far the cart
//    strays, with a quarter of its actions replaced by random pushes, as in behaviour_cloning.
//
// Writes expert_episode.csv, gail_episode.csv, gail_logit_episode.csv and
// gail_absorbing_episode.csv, one test episode of the expert and of each greedy GAIL policy, for
// examples/tools/cart_pole_gif.py.
//
// Usage: gail_cartpole [--demonstrations 1] [--episodes 600]

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/irl/learned_reward.h"
#include "bitrl/maths/statistics/distributions/torch_categorical.h"
#include "bitrl/rl/algorithms/pg/ppo.h"
#include "bitrl/rl/algorithms/pg/ppo_config.h"
#include "bitrl/rl/irl/demonstrations.h"
#include "bitrl/rl/irl/gail.h"
#include "bitrl/rl/irl/neural_behaviour_cloning.h"

#include <torch/torch.h>

#include <any>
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
using bitrl::rl::irl::BehaviourCloning;
using bitrl::rl::irl::BehaviourCloningConfig;
using bitrl::rl::irl::GAILDiscriminator;
using bitrl::rl::irl::GAILDiscriminatorConfig;
using bitrl::rl::irl::GAILReward;
using bitrl::rl::irl::GAILRewardForm;
using bitrl::rl::irl::record_demonstrations;

typedef std::vector<real_t> PoleState;

const uint_t MAX_STEPS = 500;
const uint_t EPISODES_PER_UPDATE = 5;
const uint_t TEST_EPISODES = 20;
const uint_t TEST_SEED = 50000;

// the scripted expert of behaviour_cloning: push the way that brings the pole and the cart back
uint_t pole_expert(const PoleState &s)
{
    return s[2] + 0.5 * s[3] + 0.05 * s[0] + 0.2 * s[1] > 0.0 ? 1 : 0;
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

// the share of the actions replaced by a random push in the tests, as in behaviour_cloning
const real_t PUSHES = 0.25;

// how a policy does in TEST_EPISODES episodes in which a share PUSHES of its actions is replaced
// by a random push, the same starts and the same pushes for every policy
struct Score
{
    real_t steps{0.0};
    real_t agreement{0.0};
    real_t cart{0.0};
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
    uint_t agree = 0;
    for (const auto &t : episodes)
    {
        for (uint_t i = 0; i < t.n_steps(); ++i)
        {
            // what the policy itself would do in the state, pushed or not
            agree += policy(t.states[i]) == pole_expert(t.states[i]) ? 1 : 0;
            result.cart += std::abs(t.states[i][0]);
            ++steps;
        }
    }
    result.steps = static_cast<real_t>(steps) / TEST_EPISODES;
    result.agreement = static_cast<real_t>(agree) / steps;
    result.cart /= static_cast<real_t>(steps);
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

// the scores of one way of training, every so many episodes
struct Run
{
    std::vector<uint_t> at;
    std::vector<Score> scores;
};

bool measured(uint_t episode, uint_t episodes) { return episode % 100 == 0 || episode == episodes; }

// PPO on CartPole's own reward
Run train_ppo(uint_t episodes, Actor &actor)
{
    torch::manual_seed(1);
    actor = Actor();
    Critic critic;
    auto opt = optimisers_of(actor, critic);
    auto pole = make_pole(1);
    bitrl::rl::algos::pg::PPOSolver<CartPole, Actor, Critic> solver(ppo_config(episodes), actor,
                                                                    critic, opt.actor, opt.critic);
    solver.actions_before_training_begins(pole);
    Run run;
    for (uint_t e = 0; e <= episodes; ++e)
    {
        if (measured(e, episodes))
        {
            run.at.push_back(e);
            run.scores.push_back(score([&actor](const PoleState &s) { return actor->greedy(s); }));
        }
        if (e < episodes)
        {
            solver.on_training_episode(pole, e);
        }
    }
    return run;
}

// GAIL: PPO on the reward of the discriminator, the discriminator on the pairs PPO visited. With
// `absorbing`, the discriminator also learns the absorbing state the episode enters when the pole
// falls; the expert's demonstrations are only cut short, after MAX_STEPS steps, so it never does.
Run train_gail(uint_t episodes, const bitrl::rl::irl::Demonstrations<PoleState, uint_t> &demos,
               GAILRewardForm form, bool absorbing, Actor &actor)
{
    torch::manual_seed(1);
    actor = Actor();
    Critic critic;
    auto opt = optimisers_of(actor, critic);
    GAILDiscriminatorConfig d_config;
    d_config.seed = 2;
    d_config.absorbing = absorbing;
    GAILDiscriminator discriminator(demos, 4, 2, d_config,
                                    [](const auto &t) { return t.n_steps() < MAX_STEPS; });
    GAILReward reward(discriminator, form, ppo_config(episodes).gamma);
    LearnedReward<CartPole, GAILReward> env(make_pole(1), reward);

    typedef LearnedReward<CartPole, GAILReward> env_type;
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
        if ((e + 1) % EPISODES_PER_UPDATE == 0)
        {
            discriminator.update(reward.pairs());
            reward.clear();
        }
    }
    return run;
}

// one test episode of a policy, as examples/tools/cart_pole_gif.py reads it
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

void print_score(const char *name, const Score &s)
{
    std::printf("   %-30s %8.1f %10.1f%% %9.3f\n", name, s.steps, 100.0 * s.agreement, s.cart);
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_demonstrations = 1;
    uint_t episodes = 600;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--demonstrations")
        {
            n_demonstrations = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (option == "--episodes")
        {
            episodes = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }
    torch::set_num_threads(1);

    auto pole = make_pole(0);
    const auto demos = record_demonstrations(pole, pole_expert, n_demonstrations, 0);
    std::printf("1. The expert: %lu demonstration%s, %lu state-action pairs\n", n_demonstrations,
                n_demonstrations == 1 ? "" : "s", demos.n_steps());
    std::printf("   %lu test episodes, %.0f%% of the actions replaced by random pushes, the same "
                "starts and pushes\n   for every policy\n",
                TEST_EPISODES, 100.0 * PUSHES);
    std::printf("   %-30s %8s %11s %9s\n", "", "steps", "expert's", "|cart|");
    print_score("the expert", score(pole_expert));
    std::mt19937_64 rng(3);
    print_score("pushing at random",
                score([&rng](const PoleState &) { return static_cast<uint_t>(rng() % 2); }));
    BehaviourCloningConfig bc_config;
    bc_config.epochs = 100;
    BehaviourCloning clone(4, 2, bc_config);
    clone.fit(demos);
    print_score("behaviour cloning",
                score([&clone](const PoleState &s) { return clone.action(s); }));
    std::printf("   steps: how long the pole stays up, of %lu; expert's: the share of the states "
                "visited in\n   which the policy would push as the expert would; |cart|: how far "
                "the cart is from the centre,\n   on average\n\n",
                MAX_STEPS);

    std::printf("2. Training for %lu episodes, the greedy policy every 100\n", episodes);
    Actor ppo_actor{nullptr}, survival_actor{nullptr}, logit_actor{nullptr},
        absorbing_actor{nullptr};
    const auto ppo = train_ppo(episodes, ppo_actor);
    const auto survival =
        train_gail(episodes, demos, GAILRewardForm::SURVIVAL, false, survival_actor);
    const auto logit = train_gail(episodes, demos, GAILRewardForm::LOGIT, false, logit_actor);
    const auto absorbing =
        train_gail(episodes, demos, GAILRewardForm::LOGIT, true, absorbing_actor);
    std::printf("   %8s   %-21s %-21s %-21s %-21s\n", "", "PPO, CartPole's reward",
                "GAIL, -log(1 - D)", "GAIL, logit of D", "GAIL, logit, absorbing");
    std::printf("   %8s   %6s %7s %6s  %6s %7s %6s  %6s %7s %6s  %6s %7s %6s\n", "episode", "steps",
                "expert", "|cart|", "steps", "expert", "|cart|", "steps", "expert", "|cart|",
                "steps", "expert", "|cart|");
    for (std::size_t k = 0; k < ppo.at.size(); ++k)
    {
        std::printf("   %8lu", ppo.at[k]);
        for (const auto *run : {&ppo, &survival, &logit, &absorbing})
        {
            const auto &s = run->scores[k];
            std::printf("   %6.1f %6.1f%% %6.3f", s.steps, 100.0 * s.agreement, s.cart);
        }
        std::printf("\n");
    }

    // one episode of each, for the GIF
    write_episode(pole_expert, "expert_episode.csv");
    write_episode([&](const PoleState &st) { return survival_actor->greedy(st); },
                  "gail_episode.csv");
    write_episode([&](const PoleState &st) { return logit_actor->greedy(st); },
                  "gail_logit_episode.csv");
    write_episode([&](const PoleState &st) { return absorbing_actor->greedy(st); },
                  "gail_absorbing_episode.csv");
    std::printf("\n   wrote expert_episode.csv, gail_episode.csv, gail_logit_episode.csv and\n"
                "   gail_absorbing_episode.csv\n");
    return 0;
}
