// AlphaZero learns Connect2 and tic-tac-toe from their rules, by playing itself, and is measured
// against the perfect player of minimax as it learns.
//
// RLSerialAgentTrainer runs the iterations, with the game's start as its environment. Every
// iteration plays self-play games with the best network so far, trains a candidate on the most
// recent positions, and, in tic-tac-toe, plays it against the best network, which it replaces if it
// scores 55%. Every few iterations, and at the end, the example measures over every position where
// the game goes on:
// - the share in which the network alone, its highest prior, plays an optimal move;
// - the same share for the search with the network;
// - the mean error of the network's value against the exact value;
// and plays the search against minimax and a random player, moving first and second.

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/episode_info.h"
#include "bitrl/rl/games/alpha_zero.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/games/players.h"
#include "bitrl/rl/games/puct_search.h"
#include "bitrl/rl/trainers/rl_serial_agent_trainer.h"

#include <torch/torch.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::Connect2Game;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::EpisodeInfo;
using bitrl::rl::RLSerialAgentTrainer;
using bitrl::rl::games::AlphaZero;
using bitrl::rl::games::AlphaZeroConfig;
using bitrl::rl::games::MatchResult;
using bitrl::rl::games::Minimax;
using bitrl::rl::games::MinimaxPlayer;
using bitrl::rl::games::NetworkEvaluator;
using bitrl::rl::games::play_match;
using bitrl::rl::games::PriorPlayer;
using bitrl::rl::games::PUCTPlayer;
using bitrl::rl::games::RandomPlayer;

struct Options
{
    std::string game{"both"};
    uint_t iterations{0};
    uint_t games{0};
    uint_t simulations{0};
    uint_t eval_games{50};
    uint_t positions{0};
};

template <typename Game>
void reachable(const Game &game, std::unordered_set<std::uint64_t> &seen,
               std::vector<Game> &positions)
{
    if (game.is_over() || !seen.insert(game.key()).second)
    {
        return;
    }
    positions.push_back(game);
    for (const auto move : game.legal_moves())
    {
        auto next = game;
        next.play(move);
        reachable(next, seen, positions);
    }
}

real_t percent(uint_t n, uint_t of)
{
    return 100.0 * static_cast<real_t>(n) / static_cast<real_t>(std::max<uint_t>(of, 1));
}

// measures a player against the exact solution of its game
template <typename Game> class Measure
{
  public:
    Measure(uint_t n_positions, uint_t n_games) : n_games_(n_games)
    {
        std::unordered_set<std::uint64_t> seen;
        reachable(Game(), seen, positions_);
        if (n_positions > 0 && n_positions < positions_.size())
        {
            std::mt19937 generator(3);
            std::shuffle(positions_.begin(), positions_.end(), generator);
            positions_.resize(n_positions);
        }
        std::printf("  measured over %zu positions where the game goes on, %u games against each "
                    "opponent in each order\n",
                    positions_.size(), static_cast<unsigned>(n_games_));
        std::printf("  %9s %13s %13s %11s %14s %15s %15s %16s\n", "iteration", "network best",
                    "search best", "value error", "minimax first", "minimax second", "random first",
                    "random second");
        std::printf("  %9s %13s %13s %11s %14s %15s %15s %16s\n", "", "", "", "", "(lost)",
                    "(lost)", "(won / lost)", "(won / lost)");
    }

    void operator()(uint_t iteration, AlphaZero<Game> &alpha_zero)
    {
        auto &evaluator = alpha_zero.evaluator();
        PriorPlayer<Game, NetworkEvaluator<Game>> network(evaluator);
        PUCTPlayer<Game, NetworkEvaluator<Game>> search(alpha_zero.search_config(false), evaluator);
        uint_t network_best = 0;
        uint_t search_best = 0;
        real_t value_error = 0.0;
        for (const auto &position : positions_)
        {
            const auto best = minimax_.best_moves(position);
            network_best +=
                std::find(best.begin(), best.end(), network.select(position)) != best.end();
            search_best +=
                std::find(best.begin(), best.end(), search.select(position)) != best.end();
            value_error += std::abs(evaluator.evaluate(position).value - minimax_.value(position));
        }
        const auto n = static_cast<uint_t>(positions_.size());

        MinimaxPlayer<Game> perfect(11);
        RandomPlayer<Game> random(13);
        const Game start;
        const MatchResult first = play_match(start, search, perfect, n_games_);
        const MatchResult second = play_match(start, perfect, search, n_games_);
        const MatchResult random_first = play_match(start, search, random, n_games_);
        const MatchResult random_second = play_match(start, random, search, n_games_);
        std::printf("  %9u %12.1f%% %12.1f%% %11.3f %13.0f%% %14.0f%% %8.0f%% / %3.0f%% %9.0f%% / "
                    "%3.0f%%\n",
                    static_cast<unsigned>(iteration), percent(network_best, n),
                    percent(search_best, n), value_error / static_cast<real_t>(n),
                    percent(first.losses, n_games_), percent(second.wins, n_games_),
                    percent(random_first.wins, n_games_), percent(random_first.losses, n_games_),
                    percent(random_second.losses, n_games_), percent(random_second.wins, n_games_));
    }

  private:
    uint_t n_games_;
    std::vector<Game> positions_;
    Minimax<Game> minimax_;
};

// AlphaZero, with a hook the trainer calls after every iteration: a line of what it did, and every
// few iterations a measure
template <typename Game> struct Learner
{
    AlphaZero<Game> &alpha_zero;
    Measure<Game> &measure;
    uint_t measure_every;
    uint_t n_iterations;
    std::vector<std::string> lines;

    EpisodeInfo on_training_episode(Game &start, uint_t iteration)
    {
        return alpha_zero.on_training_episode(start, iteration);
    }

    void actions_after_episode_ends(Game &, uint_t iteration, const EpisodeInfo &info)
    {
        const auto &it = alpha_zero.history().back();
        char line[200];
        std::snprintf(line, sizeof(line), "  %9u %10u %10u %13.3f %13.3f %12.3f %11s %8.1f",
                      static_cast<unsigned>(iteration + 1), static_cast<unsigned>(it.positions),
                      static_cast<unsigned>(it.buffer), it.policy_loss, it.value_loss,
                      it.first_player_score,
                      it.gate_score < 0.0
                          ? "-"
                          : (std::to_string(static_cast<int>(std::round(100.0 * it.gate_score))) +
                             (it.accepted ? "% kept" : "% no"))
                                .c_str(),
                      info.total_time.count());
        lines.emplace_back(line);
        if ((iteration + 1) % measure_every == 0 || iteration + 1 == n_iterations)
        {
            measure(iteration + 1, alpha_zero);
        }
    }
};

template <typename Game>
void learn(const char *name, AlphaZeroConfig config, uint_t n_iterations, uint_t measure_every,
           const Options &options)
{
    if (options.games > 0)
    {
        config.games_per_iteration = options.games;
    }
    if (options.simulations > 0)
    {
        config.n_simulations = options.simulations;
    }
    if (options.iterations > 0)
    {
        n_iterations = options.iterations;
    }
    std::printf("\n%s: %u iterations of %u self-play games, %u simulations a move, network %s\n",
                name, static_cast<unsigned>(n_iterations),
                static_cast<unsigned>(config.games_per_iteration),
                static_cast<unsigned>(config.n_simulations),
                std::accumulate(config.hidden.begin(), config.hidden.end(), std::string(),
                                [](const std::string &s, uint_t h)
                                { return s + (s.empty() ? "" : "-") + std::to_string(h); })
                    .c_str());

    AlphaZero<Game> alpha_zero(config);
    Measure<Game> measure(options.positions, options.eval_games);
    measure(0, alpha_zero);
    Learner<Game> learner{alpha_zero, measure, measure_every, n_iterations, {}};
    RLSerialAgentTrainer<Game, Learner<Game>> trainer({.n_episodes = n_iterations}, learner);
    Game start;
    const auto result = trainer.train(start);

    std::printf("  every iteration:\n");
    std::printf("  %9s %10s %10s %13s %13s %12s %11s %8s\n", "iteration", "positions", "buffer",
                "policy loss", "value loss", "first's mean", "gate", "seconds");
    for (const auto &line : learner.lines)
    {
        std::printf("%s\n", line.c_str());
    }
    std::printf("  %u iterations in %.1f s\n", static_cast<unsigned>(result.n_episodes()),
                std::chrono::duration<double>(result.total_time).count());
}

} // namespace

int main(int argc, char **argv)
{
    Options options;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        const std::string value(argv[i + 1]);
        const auto number = std::strtoul(value.c_str(), nullptr, 10);
        if (option == "--game")
        {
            options.game = value;
        }
        else if (option == "--iterations")
        {
            options.iterations = number;
        }
        else if (option == "--games")
        {
            options.games = number;
        }
        else if (option == "--simulations")
        {
            options.simulations = number;
        }
        else if (option == "--eval-games")
        {
            options.eval_games = number;
        }
        else if (option == "--positions")
        {
            options.positions = number;
        }
    }
    // the networks are small: one thread is faster than many
    torch::set_num_threads(1);

    if (options.game == "both" || options.game == "connect2")
    {
        AlphaZeroConfig config;
        config.hidden = {32};
        config.games_per_iteration = 20;
        config.n_simulations = 25;
        config.dirichlet_alpha = 1.0;
        config.temperature_moves = 1;
        config.buffer_size = 1000;
        config.batch_size = 32;
        config.learning_rate = 1.0e-2;
        learn<Connect2Game>("Connect2", config, 10, 2, options);
    }
    if (options.game == "both" || options.game == "tic_tac_toe")
    {
        AlphaZeroConfig config;
        config.hidden = {64, 64};
        config.games_per_iteration = 50;
        config.n_simulations = 50;
        config.dirichlet_alpha = 1.0;
        config.temperature_moves = 2;
        config.buffer_size = 5000;
        config.epochs = 4;
        config.batch_size = 64;
        config.learning_rate = 1.0e-3;
        config.gate_games = 20;
        config.gate_threshold = 0.55;
        learn<TicTacToe>("Tic-tac-toe", config, 30, 5, options);
    }
    return 0;
}
