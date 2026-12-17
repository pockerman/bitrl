#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/games/players.h"
#include "bitrl/rl/games/puct_search.h"

#include <gtest/gtest.h>

#include <initializer_list>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::Connect2Game;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::games::Evaluation;
using bitrl::rl::games::Minimax;
using bitrl::rl::games::MinimaxPlayer;
using bitrl::rl::games::play_match;
using bitrl::rl::games::PUCTConfig;
using bitrl::rl::games::PUCTPlayer;
using bitrl::rl::games::PUCTSearch;
using bitrl::rl::games::RandomPlayer;
using bitrl::rl::games::RolloutEvaluator;
using bitrl::rl::games::visit_policy;

TicTacToe play(std::initializer_list<uint_t> moves)
{
    TicTacToe game;
    for (const auto move : moves)
    {
        game.play(move);
    }
    return game;
}

uint_t most_visited(const std::vector<real_t> &visits)
{
    return static_cast<uint_t>(std::max_element(visits.begin(), visits.end()) - visits.begin());
}

// uniform priors and the exact value of minimax
struct MinimaxEvaluator
{
    Minimax<TicTacToe> minimax;
    Evaluation evaluate(const TicTacToe &game)
    {
        return {std::vector<real_t>(TicTacToe::n_moves(), 1.0), minimax.value(game)};
    }
};

// fixed priors and a value of 0, counting its calls
struct FixedEvaluator
{
    std::vector<real_t> priors;
    uint_t calls{0};
    Evaluation evaluate(const TicTacToe &)
    {
        ++calls;
        return {priors, 0.0};
    }
};
} // namespace

TEST(TestPUCTSearch, VisitsAddUpToTheSimulations)
{
    RolloutEvaluator<TicTacToe> rollouts;
    PUCTSearch<TicTacToe, RolloutEvaluator<TicTacToe>> search({.n_simulations = 200}, rollouts);
    const auto result = search.search(TicTacToe());
    EXPECT_EQ(result.visits.size(), 9u);
    // the first simulation evaluates the root and visits no move
    EXPECT_EQ(std::accumulate(result.visits.begin(), result.visits.end(), 0.0), 199.0);
    // a node for the root and at most one for each simulation after it: none for a simulation
    // that ends in a finished game already in the tree
    EXPECT_LE(search.n_nodes(), 200u);
    EXPECT_GT(search.n_nodes(), 100u);
}

TEST(TestPUCTSearch, IllegalMovesAreNeverVisited)
{
    RolloutEvaluator<TicTacToe> rollouts;
    PUCTSearch<TicTacToe, RolloutEvaluator<TicTacToe>> search({.n_simulations = 100}, rollouts);
    const auto result = search.search(play({4, 0}));
    EXPECT_EQ(result.visits[4], 0.0);
    EXPECT_EQ(result.visits[0], 0.0);
    EXPECT_THROW(search.search(play({0, 3, 1, 4, 2})), std::logic_error);
}

TEST(TestPUCTSearch, TheFirstMoveTriedHasTheHighestPrior)
{
    FixedEvaluator evaluator{{0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.6, 0.05, 0.05}};
    PUCTSearch<TicTacToe, FixedEvaluator> search({.n_simulations = 2}, evaluator);
    const auto result = search.search(TicTacToe());
    EXPECT_EQ(result.visits[6], 1.0);
    EXPECT_EQ(evaluator.calls, 2u);
}

TEST(TestPUCTSearch, PlainMCTSWinsAndBlocks)
{
    RolloutEvaluator<TicTacToe> rollouts(4, 7);
    PUCTSearch<TicTacToe, RolloutEvaluator<TicTacToe>> search({.n_simulations = 400}, rollouts);
    // X: 0 1, O: 3 4, X to move wins at 2
    EXPECT_EQ(most_visited(search.search(play({0, 3, 1, 4})).visits), 2u);
    // X: 0 8, O: 4 1... O threatens 7 (1 4 7): X must block
    EXPECT_EQ(most_visited(search.search(play({0, 4, 8, 1})).visits), 7u);
}

TEST(TestPUCTSearch, ValuesAreSeenFromThePlayerToMove)
{
    // X to move after a corner and an edge next to it wins; O to move after X's corner draws
    MinimaxEvaluator exact;
    PUCTSearch<TicTacToe, MinimaxEvaluator> search({.n_simulations = 300}, exact);
    EXPECT_GT(search.search(play({0, 1})).value, 0.5);
    const auto after_corner = search.search(play({0}));
    // the only reply that does not lose, the centre, is the most visited
    EXPECT_EQ(most_visited(after_corner.visits), 4u);
}

TEST(TestPUCTSearch, RootNoiseChangesTheSearchButNotItsTotal)
{
    FixedEvaluator a{std::vector<real_t>(9, 1.0)};
    FixedEvaluator b{std::vector<real_t>(9, 1.0)};
    PUCTSearch<TicTacToe, FixedEvaluator> quiet({.n_simulations = 50}, a);
    PUCTSearch<TicTacToe, FixedEvaluator> noisy({.n_simulations = 50, .dirichlet_alpha = 0.3}, b);
    const auto q = quiet.search(TicTacToe()).visits;
    const auto n = noisy.search(TicTacToe()).visits;
    EXPECT_NE(q, n);
    EXPECT_EQ(std::accumulate(n.begin(), n.end(), 0.0), 49.0);
}

TEST(TestPUCTSearch, VisitPolicy)
{
    const std::vector<real_t> visits{0.0, 10.0, 30.0, 30.0};
    EXPECT_EQ(visit_policy(visits, 0.0), (std::vector<real_t>{0.0, 0.0, 0.5, 0.5}));
    const auto one = visit_policy(visits, 1.0);
    EXPECT_NEAR(one[1], 10.0 / 70.0, 1.0e-12);
    EXPECT_NEAR(one[2], 30.0 / 70.0, 1.0e-12);
    const auto cold = visit_policy(visits, 0.01);
    EXPECT_NEAR(cold[2], 0.5, 1.0e-12);
    EXPECT_THROW(visit_policy(std::vector<real_t>(4, 0.0), 1.0), std::logic_error);
}

TEST(TestPUCTSearch, ExactValuesPlayPerfectly)
{
    MinimaxEvaluator exact;
    PUCTPlayer<TicTacToe, MinimaxEvaluator> player({.n_simulations = 50}, exact);
    MinimaxPlayer<TicTacToe> perfect(5);
    RandomPlayer<TicTacToe> random(6);
    EXPECT_EQ(play_match(TicTacToe(), player, perfect, 20).losses, 0u);
    EXPECT_EQ(play_match(TicTacToe(), random, player, 50).wins, 0u);
}

TEST(TestPUCTSearch, PlainMCTSWinsConnect2)
{
    RolloutEvaluator<Connect2Game> rollouts(1, 3);
    PUCTPlayer<Connect2Game, RolloutEvaluator<Connect2Game>> player({.n_simulations = 200},
                                                                    rollouts);
    RandomPlayer<Connect2Game> random(4);
    // a middle start wins whatever the second player does
    EXPECT_EQ(play_match(Connect2Game(), player, random, 30).wins, 30u);
}
