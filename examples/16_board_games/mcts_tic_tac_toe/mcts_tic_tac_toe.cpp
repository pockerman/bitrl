// Monte Carlo tree search with the PUCT rule of AlphaZero, on tic-tac-toe, measured against the
// perfect player of minimax as the number of simulations per move grows.
//
// Two evaluators of a new position:
// 1. rollouts: uniform priors and one random game to the end, which makes the search plain MCTS;
// 2. exact values: uniform priors and the value minimax gives, the best a value network could
// learn.
//
// For each, and each number of simulations:
// - the share of the 4,520 positions where the game goes on in which the move the search plays is
//   one minimax says is optimal;
// - games against the perfect player, the search moving first and second, and against a random
//   player.

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/games/players.h"
#include "bitrl/rl/games/puct_search.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::games::Evaluation;
using bitrl::rl::games::MatchResult;
using bitrl::rl::games::Minimax;
using bitrl::rl::games::MinimaxPlayer;
using bitrl::rl::games::play_match;
using bitrl::rl::games::PUCTConfig;
using bitrl::rl::games::PUCTPlayer;
using bitrl::rl::games::RandomPlayer;
using bitrl::rl::games::RolloutEvaluator;

// uniform priors and the exact value of the position
struct ExactEvaluator
{
    Minimax<TicTacToe> minimax;
    Evaluation evaluate(const TicTacToe &game)
    {
        return {std::vector<real_t>(TicTacToe::n_moves(), 1.0), minimax.value(game)};
    }
};

// every position that can be reached where the game goes on
void reachable(const TicTacToe &game, std::unordered_set<std::uint64_t> &seen,
               std::vector<TicTacToe> &positions)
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
    return 100.0 * static_cast<real_t>(n) / static_cast<real_t>(of);
}

template <typename Evaluator>
void measure(const char *name, Evaluator &evaluator, const std::vector<uint_t> &budgets,
             const std::vector<TicTacToe> &positions, Minimax<TicTacToe> &minimax, uint_t n_games)
{
    std::printf("\n%s\n", name);
    std::printf(
        "  simulations  optimal moves  vs minimax first  vs minimax second  vs random first  "
        "vs random second  ms a move\n");
    std::printf(
        "                              (lost)            (lost)             (won / lost)     "
        "(won / lost)\n");
    for (const auto n_simulations : budgets)
    {
        PUCTConfig config;
        config.n_simulations = n_simulations;
        config.seed = 7;
        PUCTPlayer<TicTacToe, Evaluator> search(config, evaluator);

        const auto start = std::chrono::steady_clock::now();
        uint_t optimal = 0;
        for (const auto &position : positions)
        {
            const auto best = minimax.best_moves(position);
            if (std::find(best.begin(), best.end(), search.select(position)) != best.end())
            {
                ++optimal;
            }
        }
        const real_t ms =
            std::chrono::duration<real_t, std::milli>(std::chrono::steady_clock::now() - start)
                .count() /
            static_cast<real_t>(positions.size());

        MinimaxPlayer<TicTacToe> perfect(11);
        RandomPlayer<TicTacToe> random(13);
        const TicTacToe empty;
        const MatchResult first = play_match(empty, search, perfect, n_games);
        const MatchResult second = play_match(empty, perfect, search, n_games);
        const MatchResult random_first = play_match(empty, search, random, n_games);
        const MatchResult random_second = play_match(empty, random, search, n_games);
        std::printf(
            "  %11u  %12.1f%%  %15.0f%%  %16.0f%%  %6.0f%% / %3.0f%%  %7.0f%% / %3.0f%%  %9.3f\n",
            static_cast<unsigned>(n_simulations), percent(optimal, positions.size()),
            percent(first.losses, n_games), percent(second.wins, n_games),
            percent(random_first.wins, n_games), percent(random_first.losses, n_games),
            percent(random_second.losses, n_games), percent(random_second.wins, n_games), ms);
    }
}

} // namespace

int main(int argc, char **argv)
{
    uint_t max_simulations = 1600;
    uint_t n_games = 100;
    uint_t n_positions = 0;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        const auto value = std::strtoul(argv[i + 1], nullptr, 10);
        if (option == "--max-simulations")
        {
            max_simulations = value;
        }
        else if (option == "--games")
        {
            n_games = value;
        }
        else if (option == "--positions")
        {
            n_positions = value;
        }
    }

    std::vector<TicTacToe> positions;
    std::unordered_set<std::uint64_t> seen;
    reachable(TicTacToe(), seen, positions);
    Minimax<TicTacToe> minimax;
    minimax.value(TicTacToe());
    // the share of legal moves that are optimal, over the positions: what a random player gets
    real_t random_share = 0.0;
    for (const auto &position : positions)
    {
        random_share += static_cast<real_t>(minimax.best_moves(position).size()) /
                        static_cast<real_t>(position.legal_moves().size());
    }
    random_share /= static_cast<real_t>(positions.size());
    if (n_positions > 0 && n_positions < positions.size())
    {
        std::mt19937 generator(3);
        std::shuffle(positions.begin(), positions.end(), generator);
        positions.resize(n_positions);
    }
    std::printf("Tic-tac-toe: %zu positions where the game goes on; a random move is optimal in "
                "%.1f%% of them "
                "on average\n",
                seen.size(), 100.0 * random_share);
    std::printf("Every row: %zu positions, %u games against each opponent in each order\n",
                positions.size(), static_cast<unsigned>(n_games));

    std::vector<uint_t> budgets;
    for (const uint_t n : {2u, 5u, 10u, 25u, 50u, 100u, 200u, 400u, 800u, 1600u})
    {
        if (n <= max_simulations)
        {
            budgets.push_back(n);
        }
    }

    RolloutEvaluator<TicTacToe> rollouts(1, 5);
    measure("Plain MCTS: uniform priors, one random rollout a leaf", rollouts, budgets, positions,
            minimax, n_games);
    ExactEvaluator exact;
    measure("Uniform priors, exact values from minimax", exact, budgets, positions, minimax,
            n_games);
    return 0;
}
