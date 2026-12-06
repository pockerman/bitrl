#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/base/bitrl_types.h"

#include "bitrl/maths/optimization/optimizer_type.h"
#include "bitrl/maths/optimization/pytorch_optimizer_factory.h"
#include "bitrl/maths/statistics/distributions/torch_normal.h"
#include "bitrl/rl/algorithms/pg/ppo.h"
#include "bitrl/rl/algorithms/pg/ppo_config.h"
#include "bitrl/rl/trainers/rl_serial_agent_trainer.h"
#include "bitrl/utils/torch_adaptor.h"

#include "bitrl/base/bitrl_log.h"
#include "bitrl/envs/gymnasium/box2d/lunar_lander_env.h"
#include "bitrl/network/rest_rl_env_client.h"
#include "bitsim/utils/io/csv_file_writer.h"

#include <torch/torch.h>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace rl_example_11
{

const std::string SERVER_URL = "http://0.0.0.0:8001/api/v1";
const std::string EXPERIMENT_ID = "1";
const std::string POLICY = "policy.csv";

namespace F = torch::nn::functional;

using bitrl::DeviceType;
using bitrl::real_t;
using bitrl::torch_tensor_t;
using bitrl::uint_t;
using bitrl::maths::stats::TorchNormalDist;
using bitrl::network::RESTRLEnvClient;
using bitrl::rl::RLSerialAgentTrainer;
using bitrl::rl::RLSerialTrainerConfig;
using bitrl::rl::algos::pg::PPOConfig;
using bitrl::rl::algos::pg::PPOSolver;
using bitrl::utils::pytorch::TorchAdaptor;

typedef bitrl::envs::gymnasium::LunarLanderContinuousEnv env_type;

/// Layer sizes for Actor
const uint_t L1 = 8;
const uint_t L2 = 128;
const uint_t L3 = 64;
constexpr real_t LEARNING_RATE = 3.0e-4;
const auto N_EPISODES = 2000;

/// The log probability of an action squashed into [-1, 1] with tanh, when the
/// action before the squashing was drawn from dist: the log probability of the
/// unsquashed action, recovered with atanh, corrected for the squashing. The
/// action is clamped away from -1 and 1, where atanh is infinite. act and
/// evaluate both use this, so the log probability PPO stores when it collects
/// an action is the one it computes for it when it updates: had act used the
/// sample itself, every sample beyond atanh(1 - 1e-6) = 7.25 in float32 would
/// come back as 7.25, and the ratio would be off before any update, by an
/// amount that grows as the standard deviation shrinks
torch_tensor_t squashed_log_prob(TorchNormalDist &dist, const torch_tensor_t &action)
{
    const auto squashed = action.clamp(-1.0 + 1e-6, 1.0 - 1e-6);
    const auto raw = torch::atanh(squashed);
    return dist.log_prob(raw).sum(-1) - torch::log(1 - squashed.pow(2) + 1e-6).sum(-1);
}

// create the Action network
class ActorNetImpl : public torch::nn::Module
{
  public:
    ActorNetImpl();
    std::pair<torch::Tensor, torch::Tensor> forward(torch_tensor_t state);

    template <typename StateTp>
    std::tuple<std::vector<real_t>, torch_tensor_t> act(const StateTp &state);

    /// Evaluate the actor
    /// @param states //
    /// @param actions
    /// @return
    std::tuple<torch_tensor_t, torch_tensor_t, torch_tensor_t> evaluate(torch_tensor_t states,
                                                                        torch_tensor_t actions);

  private:
    torch::nn::Linear fc1_;
    torch::nn::Linear fc2_;
    torch::nn::Linear mean_layer_;

    // the log of the standard deviation of every action, learned but the same
    // in every state
    torch_tensor_t log_std_;
};

ActorNetImpl::ActorNetImpl()
    : torch::nn::Module(), fc1_(torch::nn::Linear(L1, L2)), fc2_(torch::nn::Linear(L2, L3)),
      mean_layer_(torch::nn::Linear(L3, 2))
{
    register_module("fc1_", fc1_);
    register_module("fc2_", fc2_);
    register_module("mean_layer_", mean_layer_);

    // start with a standard deviation of exp(-0.5) = 0.6: wide enough to
    // explore, narrow enough that tanh does not squash most samples to -1 or 1
    log_std_ = register_parameter("log_std_", torch::full({2}, -0.5));
}

template <typename StateTp>
std::tuple<std::vector<real_t>, torch_tensor_t> ActorNetImpl::act(const StateTp &state)
{

    auto torch_state = torch::tensor(state, torch::dtype(torch::kFloat32));
    auto [mean, log_std] = this->forward(torch_state);
    auto std = torch::exp(log_std);

    auto dist = TorchNormalDist(mean, std);

    // sample an action and squash it into [-1, 1]
    auto action = torch::tanh(dist.sample());

    // the log probability of the squashed action, computed the same way
    // evaluate computes it in the PPO update, so that before any update
    // the ratio of the new and the old probability is exactly 1
    auto corrected_log_prob = squashed_log_prob(dist, action);

    auto clamped_action = TorchAdaptor::to_vector<real_t>(action.to(torch::kDouble));
    return {clamped_action, corrected_log_prob};
}

std::pair<torch_tensor_t, torch_tensor_t> ActorNetImpl::forward(torch_tensor_t state)
{

    state = torch::tanh(fc1_->forward(state));
    state = torch::tanh(fc2_->forward(state));
    auto mean = mean_layer_->forward(state);

    // a standard deviation between exp(-5) and exp(0.5), the same shape as the
    // mean so that it works for one state and for a batch
    auto log_std = torch::clamp(log_std_, -5.0, 0.5).expand_as(mean);
    return {mean, log_std};
}

std::tuple<torch_tensor_t, torch_tensor_t, torch_tensor_t>
ActorNetImpl::evaluate(torch_tensor_t states, torch_tensor_t actions)
{
    // forward gives the log of the standard deviation
    auto [mean, log_std] = this->forward(states);
    auto dist = TorchNormalDist(mean, torch::exp(log_std));

    // act squashed the sampled action into [-1, 1] with tanh, and corrected its
    // log probability for that; use the same function on the stored actions
    auto log_probs = squashed_log_prob(dist, actions);
    auto entropy = dist.entropy().sum(-1).mean();
    return {log_probs, entropy, mean};
}

/// The Critic network
class CriticNetImpl : public torch::nn::Module
{
  public:
    CriticNetImpl();
    torch_tensor_t forward(torch_tensor_t state);

    template <typename StateTp> torch_tensor_t evaluate(const StateTp &state);

  private:
    torch::nn::Linear fc1_;
    torch::nn::Linear fc2_;
    torch::nn::Linear fc3_;
};

CriticNetImpl::CriticNetImpl()
    : torch::nn::Module(), fc1_(torch::nn::Linear(L1, L2)), fc2_(torch::nn::Linear(L2, 256)),
      fc3_(torch::nn::Linear(256, 1))
{
    register_module("fc1_", fc1_);
    register_module("fc2_", fc2_);
    register_module("fc3_", fc3_);
}

torch_tensor_t CriticNetImpl::forward(torch_tensor_t state)
{

    auto output = F::relu(fc1_->forward(state));
    output = F::relu(fc2_->forward(output));
    output = fc3_->forward(output);
    return output;
}

template <typename StateTp> torch_tensor_t CriticNetImpl::evaluate(const StateTp &state)
{

    auto torch_state = torch::tensor(state);
    return forward(torch_state);
}

TORCH_MODULE(ActorNet);
TORCH_MODULE(CriticNet);

} // namespace rl_example_11

int main(int argc, char **argv)
{

    // --clip-critic clips the critic's gradient norm too; it does not help on LunarLander,
    // see the page of the example
    bool clip_critic = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--clip-critic")
        {
            clip_critic = true;
        }
    }

    BITRL_LOG_INFO << "Starting agent training";
    BITRL_LOG_INFO << "Clipping the gradient norm of the actor"
                   << (clip_critic ? " and of the critic" : " only");
    using namespace rl_example_11;

    try
    {

        // let's create a directory where we want to
        // store all the results from running a simualtion
        std::filesystem::create_directories("experiments/" + EXPERIMENT_ID);

        torch::manual_seed(42);
        RESTRLEnvClient server(SERVER_URL, true);

        // create the environment
        env_type env(server);

        BITRL_LOG_INFO << "Creating environment...";
        std::unordered_map<std::string, std::any> options;
        std::unordered_map<std::string, std::any> reset_options;
        env.make("v3", options, reset_options);
        env.reset();

        BITRL_LOG_INFO << "Done...";
        BITRL_LOG_INFO << "Number of actions=" << env.n_actions();

        PPOConfig ppo_config;
        // Gymnasium ends LunarLander after 1000 steps
        ppo_config.max_itrs_per_episode = 1000;
        ppo_config.clip_epsilon = 0.2;
        ppo_config.gamma = 0.99;
        ppo_config.n_episodes = N_EPISODES;
        ppo_config.device_type = DeviceType::CPU;
        // clip the norm of the actor's gradient, and the critic's with --clip-critic
        ppo_config.clip_policy_grad = true;
        ppo_config.max_grad_norm_policy = 0.5;
        ppo_config.clip_critic_grad = clip_critic;
        ppo_config.max_grad_norm_critic = 0.5;

        ActorNet policy;
        CriticNet critic;

        std::map<std::string, std::any> opt_options;
        opt_options.insert(std::make_pair("lr", LEARNING_RATE));

        using namespace bitrl::maths::optim::pytorch;
        using namespace bitrl::maths::optim;

        auto pytorch_ops = build_pytorch_optimizer_options(OptimizerType::ADAM, opt_options);

        auto policy_optimizer = build_pytorch_optimizer(OptimizerType::ADAM, *policy, pytorch_ops);

        auto critic_optimizer = build_pytorch_optimizer(OptimizerType::ADAM, *critic, pytorch_ops);

        typedef PPOSolver<env_type, ActorNet, CriticNet> solver_type;

        solver_type solver(ppo_config, policy, critic, policy_optimizer, critic_optimizer);

        RLSerialTrainerConfig config;
        config.n_episodes = N_EPISODES;
        config.output_msg_frequency = 20;

        RLSerialAgentTrainer<env_type, solver_type> trainer(config, solver);

        auto info = trainer.train(env);

        BITRL_LOG_INFO << "Training info...";
        BITRL_LOG_INFO << info;

        // land 10 times with the greedy policy, tanh of the mean, each from the
        // next seed, and write the actions of every landing to episode_<k>.csv
        // for examples/tools/episode_gif.py
        {
            policy->eval();
            torch::NoGradGuard no_grad;
            real_t sum = 0.0;
            uint_t landed = 0;
            for (uint_t k = 0; k < 10; ++k)
            {
                std::ofstream episode_file("episode_" + std::to_string(k) + ".csv");
                // all the digits: a landing is chaotic, and a replay from rounded
                // actions drifts away from it
                episode_file << std::setprecision(17);
                auto time_step = env.reset();
                episode_file << "# seed " << env.last_reset_seed() << "\n";
                real_t total_reward = 0.0;
                uint_t steps = 0;
                while (!time_step.done() && steps < 1000)
                {
                    auto state =
                        torch::tensor(time_step.observation(), torch::dtype(torch::kFloat32));
                    auto [mean, log_std] = policy->forward(state);
                    const auto action =
                        TorchAdaptor::to_vector<real_t>(torch::tanh(mean).to(torch::kDouble));
                    episode_file << action[0] << "," << action[1] << "\n";
                    time_step = env.step(action);
                    total_reward += time_step.reward();
                    steps += 1;
                }
                sum += total_reward;
                landed += total_reward >= 200.0 ? 1 : 0;
                std::cout << "Greedy landing " << k << " from seed " << env.last_reset_seed()
                          << ": return " << total_reward << " in " << steps << " steps"
                          << std::endl;
            }
            std::cout << "The greedy policy scored 200 or more in " << landed
                      << " of 10 landings, with a mean return of " << sum / 10.0 << std::endl;
        }

        auto experiment_path = std::string("experiments/") + EXPERIMENT_ID;

        // write the loss values
        auto &policy_loss_vals = solver.get_monitor().policy_loss_values;

        bitsim::utils::io::CSVWriter loss_csv_writer(
            experiment_path + "/" + "policy_loss.csv",
            bitsim::utils::io::CSVWriter::default_delimiter());
        loss_csv_writer.open();

        auto episode_counter = 0;
        for (uint_t i = 0; i < policy_loss_vals.size(); ++i)
        {
            std::tuple<uint_t, real_t> row = {episode_counter++, policy_loss_vals[i]};
            loss_csv_writer.write_row(row);
        }

        loss_csv_writer.close();

        // write the loss values
        auto &critic_loss_vals = solver.get_monitor().critic_loss_values;

        bitsim::utils::io::CSVWriter critic_csv_writer(
            experiment_path + "/" + "critic_loss.csv",
            bitsim::utils::io::CSVWriter::default_delimiter());
        critic_csv_writer.open();

        episode_counter = 0;
        for (uint_t i = 0; i < critic_loss_vals.size(); ++i)
        {
            std::tuple<uint_t, real_t> row = {episode_counter++, critic_loss_vals[i]};
            critic_csv_writer.write_row(row);
        }

        critic_csv_writer.close();

        auto &rewards = solver.get_monitor().rewards;
        bitsim::utils::io::CSVWriter rewards_csv_writer(
            experiment_path + "/" + "rewards.csv",
            bitsim::utils::io::CSVWriter::default_delimiter());
        rewards_csv_writer.open();

        episode_counter = 0;
        for (uint_t i = 0; i < rewards.size(); ++i)
        {
            std::tuple<uint_t, real_t> row = {episode_counter++, rewards[i]};
            rewards_csv_writer.write_row(row);
        }

        rewards_csv_writer.close();

        auto &episode_duration = solver.get_monitor().episode_duration;
        bitsim::utils::io::CSVWriter episode_duration_csv_writer(
            experiment_path + "/" + "episode_duration.csv",
            bitsim::utils::io::CSVWriter::default_delimiter());
        episode_duration_csv_writer.open();

        episode_counter = 0;
        for (uint_t i = 0; i < episode_duration.size(); ++i)
        {
            std::tuple<uint_t, real_t> row = {episode_counter++, episode_duration[i]};
            episode_duration_csv_writer.write_row(row);
        }

        episode_duration_csv_writer.close();
        BITRL_LOG_INFO << "Finished agent training";
    }
    catch (std::exception &e)
    {
        std::cout << e.what() << std::endl;
    }
    catch (...)
    {

        std::cout << "Unknown exception occured" << std::endl;
    }
    return 0;
}
#else
#include <iostream>

int main()
{

    std::cout << "This example requires PyTorch. Reconfigure bitrl with USE_PYTORCH fag turned ON."
              << std::endl;
    return 1;
}
#endif
