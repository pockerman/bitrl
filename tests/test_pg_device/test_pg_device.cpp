// The policy-gradient solvers on each device libtorch can see: REINFORCE, A2C, PPO, parallel,
// distributed and recurrent PPO move their networks to the device in their configuration, and a
// few episodes of CartPole train there; the parameters and gradients that distributed training
// exchanges come and go through the CPU. On a machine without a GPU only the CPU runs.

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/classic_control/cart_pole.h"
#include "bitrl/envs/parallel_envs.h"
#include "bitrl/maths/statistics/distributions/torch_categorical.h"
#include "bitrl/rl/algorithms/pg/a2c.h"
#include "bitrl/rl/algorithms/pg/a2c_config.h"
#include "bitrl/rl/algorithms/pg/distributed_ppo.h"
#include "bitrl/rl/algorithms/pg/parallel_ppo.h"
#include "bitrl/rl/algorithms/pg/ppo.h"
#include "bitrl/rl/algorithms/pg/ppo_config.h"
#include "bitrl/rl/algorithms/pg/recurrent_actor_critic.h"
#include "bitrl/rl/algorithms/pg/recurrent_ppo.h"
#include "bitrl/rl/algorithms/pg/reinforce.h"
#include "bitrl/rl/algorithms/pg/reinforce_config.h"
#include "bitrl/rl/distributed/communicator.h"
#include "bitrl/rl/distributed/torch_parameters.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>
#include <torch/torch.h>
#include <unistd.h>

#include <any>
#include <cmath>
#include <memory>
#include <tuple>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::torch_tensor_t;
using bitrl::uint_t;
using bitrl::envs::ParallelEnvs;
using bitrl::envs::classic_control::CartPole;
using bitrl::maths::stats::TorchCategorical;
using bitrl::utils::pytorch::available_devices;
using bitrl::utils::pytorch::device_of;

const uint_t N_EPISODES = 3;
const uint_t MAX_STEPS = 50;

torch_tensor_t to_tensor(const std::vector<real_t> &state, torch::Device device)
{
    return torch::tensor(state, torch::kFloat32).to(device);
}

// A small actor for CartPole's two actions. act() puts the observation where the parameters are
struct ActorImpl : torch::nn::Module
{
    ActorImpl()
        : fc1(register_module("fc1", torch::nn::Linear(4, 16))),
          logits(register_module("logits", torch::nn::Linear(16, 2)))
    {
    }

    torch_tensor_t forward(torch_tensor_t states)
    {
        return logits->forward(torch::tanh(fc1->forward(states)));
    }

    // the probabilities, as REINFORCE and A2C sample from them
    std::tuple<uint_t, torch_tensor_t> act(const std::vector<real_t> &state)
    {
        TorchCategorical distribution(forward(to_tensor(state, device_of(*this))), true);
        const auto action = distribution.sample();
        return {static_cast<uint_t>(action.item<int64_t>()), distribution.log_prob(action)};
    }

    // parallel PPO's batch of states, already on the device
    std::tuple<torch_tensor_t, torch_tensor_t> act_batch(torch_tensor_t states)
    {
        TorchCategorical distribution(forward(states), true);
        const auto actions = distribution.sample();
        return {actions, distribution.log_prob(actions)};
    }

    // PPO's batch of states and actions, already on the device
    std::tuple<torch_tensor_t, torch_tensor_t, torch_tensor_t> evaluate(torch_tensor_t states,
                                                                        torch_tensor_t actions)
    {
        const auto out = forward(states);
        TorchCategorical distribution(out, true);
        return {distribution.log_prob(actions.view({-1})), distribution.entropy().mean(), out};
    }

    torch::nn::Linear fc1;
    torch::nn::Linear logits;
};
TORCH_MODULE(Actor);

struct CriticImpl : torch::nn::Module
{
    CriticImpl()
        : fc1(register_module("fc1", torch::nn::Linear(4, 16))),
          value(register_module("value", torch::nn::Linear(16, 1)))
    {
    }

    torch_tensor_t forward(torch_tensor_t states)
    {
        return value->forward(torch::tanh(fc1->forward(states)));
    }

    torch_tensor_t evaluate(const std::vector<real_t> &state)
    {
        return forward(to_tensor(state, device_of(*this)));
    }

    torch::nn::Linear fc1;
    torch::nn::Linear value;
};
TORCH_MODULE(Critic);

CartPole make_pole(uint_t max_steps = MAX_STEPS)
{
    CartPole pole;
    pole.make("v1", {{"max_steps", std::any(max_steps)}}, {{"seed", std::any(uint_t{7})}});
    return pole;
}

std::unique_ptr<torch::optim::Optimizer> adam(torch::nn::Module &net)
{
    return std::make_unique<torch::optim::Adam>(net.parameters(), torch::optim::AdamOptions(1e-2));
}

// A copy of the network's parameters on the CPU, to see whether training changed them
std::vector<torch_tensor_t> snapshot(const torch::nn::Module &net)
{
    std::vector<torch_tensor_t> copy;
    for (const auto &p : net.parameters())
    {
        copy.push_back(p.detach().cpu().clone());
    }
    return copy;
}

// Every parameter is on the device and finite, and some changed since before
void expect_trained_on(const torch::nn::Module &net, const std::vector<torch_tensor_t> &before,
                       torch::Device device)
{
    const auto after = net.parameters();
    ASSERT_EQ(after.size(), before.size());
    auto changed = false;
    for (auto i = uint_t{0}; i < after.size(); ++i)
    {
        EXPECT_EQ(after[i].device(), device);
        const auto value = after[i].detach().cpu();
        EXPECT_TRUE(torch::isfinite(value).all().item<bool>());
        changed = changed || !torch::equal(value, before[i]);
    }
    EXPECT_TRUE(changed) << "training did not change the network";
}

// Train a solver for a few episodes, as a trainer would, on one CartPole or on a few in parallel
template <typename SolverType, typename EnvType> void train(SolverType &solver, EnvType &env)
{
    solver.actions_before_training_begins(env);
    for (auto episode = uint_t{0}; episode < N_EPISODES; ++episode)
    {
        solver.on_training_episode(env, episode);
    }
}

template <typename SolverType> void train(SolverType &solver)
{
    auto pole = make_pole();
    train(solver, pole);
}

ParallelEnvs<CartPole> make_poles()
{
    ParallelEnvs<CartPole> poles(3);
    poles.make("v1", {{"max_steps", std::any(MAX_STEPS)}}, {{"seed", std::any(uint_t{7})}});
    return poles;
}

bitrl::rl::algos::pg::PPOConfig ppo_config(torch::Device device)
{
    bitrl::rl::algos::pg::PPOConfig config;
    config.n_episodes = N_EPISODES;
    config.max_itrs_per_episode = MAX_STEPS;
    config.device = device;
    return config;
}

// a port for a communicator of one rank, a different one for every call
uint_t next_port()
{
    static uint_t n = 0;
    return 40000 + static_cast<uint_t>(getpid()) % 15000 + 7 * n++;
}

} // namespace

TEST(TestPGDevice, DeviceOfIsWhereTheParametersAre)
{
    Actor actor;
    EXPECT_EQ(device_of(*actor), torch::Device(torch::kCPU));
    // a network without parameters is taken to be on the CPU
    EXPECT_EQ(device_of(torch::nn::Module()), torch::Device(torch::kCPU));
    for (const auto &device : available_devices())
    {
        actor->to(device);
        EXPECT_EQ(device_of(*actor), device);
    }
}

TEST(TestPGDevice, ReinforceTrainsOnEachDevice)
{
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Actor actor;
        const auto before = snapshot(*actor);
        auto optimizer = adam(*actor);

        bitrl::rl::algos::pg::ReinforceConfig config;
        config.n_episodes = N_EPISODES;
        config.max_itrs_per_episode = MAX_STEPS;
        config.gamma = 0.99;
        config.device = device;
        bitrl::rl::algos::pg::ReinforceSolver<CartPole, Actor> solver(config, actor, optimizer);
        EXPECT_EQ(device_of(*actor), device);

        train(solver);
        expect_trained_on(*actor, before, device);
    }
}

TEST(TestPGDevice, A2CTrainsOnEachDevice)
{
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Actor actor;
        Critic critic;
        const auto actor_before = snapshot(*actor);
        const auto critic_before = snapshot(*critic);
        auto actor_optimizer = adam(*actor);
        auto critic_optimizer = adam(*critic);

        bitrl::rl::algos::pg::A2CConfig config;
        config.n_episodes = N_EPISODES;
        config.max_itrs_per_episode = MAX_STEPS;
        config.device = device;
        bitrl::rl::algos::pg::A2CSolver<CartPole, Actor, Critic> solver(
            config, actor, critic, actor_optimizer, critic_optimizer);
        EXPECT_EQ(device_of(*actor), device);
        EXPECT_EQ(device_of(*critic), device);

        train(solver);
        expect_trained_on(*actor, actor_before, device);
        expect_trained_on(*critic, critic_before, device);
    }
}

TEST(TestPGDevice, PPOTrainsOnEachDevice)
{
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Actor actor;
        Critic critic;
        const auto actor_before = snapshot(*actor);
        const auto critic_before = snapshot(*critic);
        auto actor_optimizer = adam(*actor);
        auto critic_optimizer = adam(*critic);

        bitrl::rl::algos::pg::PPOConfig config;
        config.n_episodes = N_EPISODES;
        config.max_itrs_per_episode = MAX_STEPS;
        config.device = device;
        bitrl::rl::algos::pg::PPOSolver<CartPole, Actor, Critic> solver(
            config, actor, critic, actor_optimizer, critic_optimizer);
        EXPECT_EQ(device_of(*actor), device);
        EXPECT_EQ(device_of(*critic), device);

        train(solver);
        expect_trained_on(*actor, actor_before, device);
        expect_trained_on(*critic, critic_before, device);
    }
}

TEST(TestPGDevice, ParallelPPOTrainsOnEachDevice)
{
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Actor actor;
        Critic critic;
        const auto actor_before = snapshot(*actor);
        const auto critic_before = snapshot(*critic);
        auto actor_optimizer = adam(*actor);
        auto critic_optimizer = adam(*critic);

        bitrl::rl::algos::pg::ParallelPPOSolver<CartPole, Actor, Critic> solver(
            ppo_config(device), actor, critic, actor_optimizer, critic_optimizer);
        EXPECT_EQ(device_of(*actor), device);

        auto poles = make_poles();
        train(solver, poles);
        expect_trained_on(*actor, actor_before, device);
        expect_trained_on(*critic, critic_before, device);
    }
}

TEST(TestPGDevice, DistributedPPOTrainsOnEachDevice)
{
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Actor actor;
        Critic critic;
        const auto actor_before = snapshot(*actor);
        const auto critic_before = snapshot(*critic);
        auto actor_optimizer = adam(*actor);
        auto critic_optimizer = adam(*critic);

        // one rank: the gradients still go through the CPU to be averaged, and come back
        bitrl::rl::distributed::TCPStoreCommunicator communicator("127.0.0.1", next_port(), 0, 1);
        bitrl::rl::algos::pg::DistributedPPOSolver<CartPole, Actor, Critic> solver(
            ppo_config(device), actor, critic, actor_optimizer, critic_optimizer, communicator);
        EXPECT_EQ(device_of(*critic), device);

        auto poles = make_poles();
        train(solver, poles);
        expect_trained_on(*actor, actor_before, device);
        expect_trained_on(*critic, critic_before, device);
    }
}

TEST(TestPGDevice, ParametersAndGradientsGoThroughTheCpu)
{
    using namespace bitrl::rl::distributed;
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        torch::manual_seed(1);
        Critic critic;
        critic->to(device);
        const auto parameters = critic->parameters();

        // no gradients yet: they read as zeros
        const auto no_gradients = flatten_gradients(parameters);
        EXPECT_EQ(no_gradients, std::vector<float>(no_gradients.size(), 0.0f));

        auto values = flatten_parameters(parameters);
        for (auto &v : values)
        {
            v += 1.0f;
        }
        set_parameters(parameters, values);
        EXPECT_EQ(flatten_parameters(parameters), values);
        EXPECT_EQ(device_of(*critic), device);

        // gradients set from the CPU land on the device, where the optimizer steps with them
        std::vector<float> gradients(values.size(), 0.5f);
        set_gradients(parameters, gradients);
        for (const auto &p : parameters)
        {
            EXPECT_EQ(p.grad().device(), device);
        }
        EXPECT_EQ(flatten_gradients(parameters), gradients);
        torch::optim::SGD sgd(parameters, torch::optim::SGDOptions(1.0));
        sgd.step();
        const auto stepped = flatten_parameters(parameters);
        for (auto i = uint_t{0}; i < values.size(); ++i)
        {
            EXPECT_FLOAT_EQ(stepped[i], values[i] - 0.5f);
        }
    }
}

TEST(TestPGDevice, RecurrentPPOTrainsOnEachDevice)
{
    using bitrl::rl::algos::pg::MemoryCell;
    using bitrl::rl::algos::pg::RecurrentActorCritic;
    for (const auto &device : available_devices())
    {
        SCOPED_TRACE(device.str());
        for (const auto cell : {MemoryCell::GRU, MemoryCell::LSTM})
        {
            torch::manual_seed(1);
            RecurrentActorCritic model(4, 2, 16, cell);
            const auto before = snapshot(*model);
            torch::optim::Adam optimizer(model->parameters(), torch::optim::AdamOptions(1e-3));

            bitrl::rl::algos::pg::RecurrentPPOConfig config;
            config.n_steps = 32;
            config.seq_len = 8;
            config.n_epochs = 2;
            config.n_minibatches = 2;
            config.device = device;
            bitrl::rl::algos::pg::RecurrentPPO<CartPole> ppo(config, model, optimizer);
            EXPECT_EQ(device_of(*model), device);

            // episodes of at most 10 steps, so that some are cut short and the value of where
            // they stopped is part of their return
            std::vector<CartPole> poles{make_pole(10), make_pole(10)};
            for (auto i = uint_t{0}; i < 2; ++i)
            {
                const auto stats = ppo.iterate(poles);
                EXPECT_GT(stats.n_episodes, 0u);
                EXPECT_TRUE(std::isfinite(stats.policy_loss));
                EXPECT_TRUE(std::isfinite(stats.value_loss));
            }
            expect_trained_on(*model, before, device);
        }
    }
}
