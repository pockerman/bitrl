#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/games/alpha_zero.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/trainers/rl_serial_agent_trainer.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>
#include <torch/torch.h>

#include <cmath>
#include <numeric>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::Connect2Game;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::RLSerialAgentTrainer;
using bitrl::rl::TrainerConfig;
using bitrl::rl::games::AlphaZero;
using bitrl::rl::games::AlphaZeroConfig;
using bitrl::rl::games::copy_weights;
using bitrl::rl::games::NetworkEvaluator;
using bitrl::rl::games::PolicyValueNet;
using bitrl::rl::games::PriorPlayer;

AlphaZeroConfig small()
{
    AlphaZeroConfig config;
    config.hidden = {32};
    config.games_per_iteration = 20;
    config.n_simulations = 20;
    config.epochs = 4;
    config.batch_size = 32;
    config.learning_rate = 1.0e-2;
    return config;
}
} // namespace

TEST(TestAlphaZero, EncodeIsFromThePlayerToMove)
{
    TicTacToe game;
    game.play(0);
    // O to move: X's stone is the opponent's
    auto planes = game.encode();
    ASSERT_EQ(planes.size(), TicTacToe::encoded_size());
    EXPECT_EQ(planes[0], 0.0f);
    EXPECT_EQ(planes[9], 1.0f);
    game.play(4);
    planes = game.encode();
    EXPECT_EQ(planes[0], 1.0f);
    EXPECT_EQ(planes[9 + 4], 1.0f);
    EXPECT_EQ(std::accumulate(planes.begin(), planes.end(), 0.0f), 2.0f);
}

TEST(TestAlphaZero, TheNetworkHasAPolicyAndAValue)
{
    PolicyValueNet net(18, 9, std::vector<uint_t>{16, 16});
    const auto [logits, values] = net->forward(torch::zeros({5, 18}));
    EXPECT_EQ(logits.sizes(), (std::vector<int64_t>{5, 9}));
    EXPECT_EQ(values.sizes(), (std::vector<int64_t>{5}));
    EXPECT_LE(values.abs().max().item<float>(), 1.0f);
    // no hidden layer: the heads read the input
    PolicyValueNet linear(18, 9, std::vector<uint_t>{});
    EXPECT_EQ(linear->forward(torch::zeros({2, 18})).first.sizes(), (std::vector<int64_t>{2, 9}));
}

TEST(TestAlphaZero, PriorsAreOnTheLegalMovesOnly)
{
    NetworkEvaluator<TicTacToe> evaluator(PolicyValueNet(18, 9, std::vector<uint_t>{16}));
    TicTacToe game;
    game.play(4);
    game.play(0);
    const auto evaluation = evaluator.evaluate(game);
    EXPECT_EQ(evaluation.priors[4], 0.0);
    EXPECT_EQ(evaluation.priors[0], 0.0);
    EXPECT_NEAR(std::accumulate(evaluation.priors.begin(), evaluation.priors.end(), 0.0), 1.0,
                1.0e-6);
    EXPECT_LE(std::abs(evaluation.value), 1.0);
}

TEST(TestAlphaZero, CopyWeightsMakesTheSameNetwork)
{
    torch::manual_seed(1);
    PolicyValueNet a(18, 9, std::vector<uint_t>{8});
    torch::manual_seed(2);
    PolicyValueNet b(18, 9, std::vector<uint_t>{8});
    const auto x = torch::rand({3, 18});
    EXPECT_FALSE(torch::allclose(a->forward(x).first, b->forward(x).first));
    copy_weights(a, b);
    EXPECT_TRUE(torch::allclose(a->forward(x).first, b->forward(x).first));
}

TEST(TestAlphaZero, SelfPlayLabelsEveryPositionWithItsOutcome)
{
    AlphaZero<TicTacToe> alpha_zero(small());
    for (int g = 0; g < 5; ++g)
    {
        const auto samples = alpha_zero.self_play(TicTacToe());
        ASSERT_GE(samples.size(), 5u);
        ASSERT_LE(samples.size(), 9u);
        for (std::size_t i = 0; i < samples.size(); ++i)
        {
            EXPECT_NEAR(std::accumulate(samples[i].policy.begin(), samples[i].policy.end(), 0.0f),
                        1.0f, 1.0e-5);
            // the players alternate, so the outcomes do
            if (i > 0)
            {
                EXPECT_EQ(samples[i].outcome, -samples[i - 1].outcome);
            }
        }
        // the last player to move won or drew: never lost
        EXPECT_GE(samples.back().outcome, 0.0f);
    }
}

TEST(TestAlphaZero, TheTrainerRunsIterations)
{
    auto config = small();
    config.games_per_iteration = 3;
    config.gate_games = 2;
    AlphaZero<TicTacToe> alpha_zero(config);
    RLSerialAgentTrainer<TicTacToe, AlphaZero<TicTacToe>> trainer({.n_episodes = 2}, alpha_zero);
    TicTacToe start;
    const auto result = trainer.train(start);
    EXPECT_EQ(result.n_episodes(), 2u);
    ASSERT_EQ(alpha_zero.history().size(), 2u);
    EXPECT_EQ(alpha_zero.history()[0].games, 3u);
    EXPECT_GE(alpha_zero.history()[1].gate_score, 0.0);
    EXPECT_LE(alpha_zero.history()[1].gate_score, 1.0);
}

TEST(TestAlphaZero, LearnsToStartConnect2InTheMiddle)
{
    torch::set_num_threads(1);
    AlphaZero<Connect2Game> alpha_zero(small());
    const Connect2Game start;
    for (uint_t i = 0; i < 8; ++i)
    {
        alpha_zero.on_training_episode(start, i);
    }
    // the network alone opens in a middle cell, and values the start as a win
    PriorPlayer<Connect2Game, NetworkEvaluator<Connect2Game>> network(alpha_zero.evaluator());
    const auto first = network.select(start);
    EXPECT_TRUE(first == 1 || first == 2);
    EXPECT_GT(alpha_zero.evaluator().evaluate(start).value, 0.3);
}

// On each device libtorch can see, the networks go there and an iteration with a gate runs
TEST(TestAlphaZero, RunsOnEachDevice)
{
    for (const auto &device : bitrl::utils::pytorch::available_devices())
    {
        SCOPED_TRACE(device.str());
        auto config = small();
        config.games_per_iteration = 3;
        config.gate_games = 2;
        config.device = device;
        AlphaZero<Connect2Game> alpha_zero(config);
        EXPECT_EQ(alpha_zero.network()->device(), device);
        alpha_zero.on_training_episode(Connect2Game(), 0);
        ASSERT_EQ(alpha_zero.history().size(), 1u);
        EXPECT_TRUE(std::isfinite(alpha_zero.history()[0].policy_loss));
        EXPECT_TRUE(std::isfinite(alpha_zero.history()[0].value_loss));
        EXPECT_EQ(alpha_zero.network()->device(), device);

        // the priors of the evaluator are a distribution over the legal moves
        const auto evaluation = alpha_zero.evaluator().evaluate(Connect2Game());
        EXPECT_NEAR(std::accumulate(evaluation.priors.begin(), evaluation.priors.end(), 0.0), 1.0,
                    1.0e-6);
    }
}
