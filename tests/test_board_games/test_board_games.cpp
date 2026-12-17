#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/games/players.h"

#include <gtest/gtest.h>

#include <initializer_list>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace
{
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::Connect2Game;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::games::MatchResult;
using bitrl::rl::games::Minimax;
using bitrl::rl::games::MinimaxPlayer;
using bitrl::rl::games::play_game;
using bitrl::rl::games::play_match;
using bitrl::rl::games::RandomPlayer;

template <typename Game> Game play(std::initializer_list<uint_t> moves)
{
    Game game;
    for (const auto move : moves)
    {
        game.play(move);
    }
    return game;
}

// plays the moves it is given, in order
struct Script
{
    std::vector<uint_t> moves;
    std::size_t next{0};
    template <typename Game> uint_t select(const Game &) { return moves.at(next++); }
};
} // namespace

TEST(TestBoardGames, TicTacToeStartsEmptyWithTheFirstPlayerToMove)
{
    const TicTacToe game;
    EXPECT_EQ(TicTacToe::n_moves(), 9u);
    EXPECT_EQ(game.legal_moves().size(), 9u);
    EXPECT_EQ(game.player(), 0u);
    EXPECT_FALSE(game.is_over());
    EXPECT_EQ(game.winner(), 2u);
}

TEST(TestBoardGames, TicTacToeLinesWin)
{
    // a row, a column and both diagonals, by the first player (X); O's stones are elsewhere
    EXPECT_EQ(play<TicTacToe>({0, 3, 1, 4, 2}).winner(), 0u);
    EXPECT_EQ(play<TicTacToe>({1, 0, 4, 2, 7}).winner(), 0u);
    EXPECT_EQ(play<TicTacToe>({0, 1, 4, 2, 8}).winner(), 0u);
    EXPECT_EQ(play<TicTacToe>({2, 0, 4, 1, 6}).winner(), 0u);
    // O wins the middle column
    const auto o_wins = play<TicTacToe>({0, 1, 2, 4, 3, 7});
    EXPECT_TRUE(o_wins.is_over());
    EXPECT_EQ(o_wins.winner(), 1u);
    // the player to move, X, lost
    EXPECT_EQ(o_wins.player(), 0u);
    EXPECT_EQ(o_wins.outcome(), -1.0);
    EXPECT_TRUE(o_wins.legal_moves().empty());
}

TEST(TestBoardGames, TicTacToeFullBoardWithoutALineIsADraw)
{
    // X O X / X O O / O X X
    const auto game = play<TicTacToe>({0, 1, 2, 4, 3, 5, 7, 6, 8});
    EXPECT_TRUE(game.is_over());
    EXPECT_EQ(game.winner(), 2u);
    EXPECT_EQ(game.outcome(), 0.0);
    std::ostringstream out;
    out << game;
    EXPECT_EQ(out.str(), "XOX\nXOO\nOXX\n");
}

TEST(TestBoardGames, IllegalMovesThrow)
{
    auto game = play<TicTacToe>({4});
    EXPECT_FALSE(game.is_legal(4));
    EXPECT_FALSE(game.is_legal(9));
    EXPECT_THROW(game.play(4), std::logic_error);
    EXPECT_THROW(game.play(9), std::logic_error);
    auto over = play<TicTacToe>({0, 3, 1, 4, 2});
    EXPECT_THROW(over.play(8), std::logic_error);
}

TEST(TestBoardGames, KeysTellPositionsApart)
{
    // the same stones in another order give the same position
    EXPECT_EQ(play<TicTacToe>({0, 4, 8}).key(), play<TicTacToe>({8, 4, 0}).key());
    EXPECT_NE(play<TicTacToe>({0, 4}).key(), play<TicTacToe>({4, 0}).key());
    EXPECT_NE(TicTacToe().key(), play<TicTacToe>({0}).key());
}

TEST(TestBoardGames, Connect2HasTheRulesOfConnect2)
{
    // two stones apart do not win; side by side they do
    const auto apart = play<Connect2Game>({0, 1, 2});
    EXPECT_FALSE(apart.is_over());
    const auto adjacent = play<Connect2Game>({1, 0, 2});
    EXPECT_TRUE(adjacent.is_over());
    EXPECT_EQ(adjacent.winner(), 0u);
    // O side by side wins for the second player
    const auto o_wins = play<Connect2Game>({0, 1, 3, 2});
    EXPECT_TRUE(o_wins.is_over());
    EXPECT_EQ(o_wins.winner(), 1u);
    // X O X O: a draw
    const auto draw = play<Connect2Game>({0, 1, 2, 3});
    EXPECT_TRUE(draw.is_over());
    EXPECT_EQ(draw.winner(), 2u);
    EXPECT_EQ(draw.outcome(), 0.0);
}

TEST(TestBoardGames, MinimaxSolvesConnect2)
{
    Minimax<Connect2Game> minimax;
    const Connect2Game start;
    // the first player wins by starting in a middle cell
    EXPECT_EQ(minimax.value(start), 1.0);
    EXPECT_EQ(minimax.best_moves(start), (std::vector<uint_t>{1, 2}));
    // from a corner, the second player can take the cell next to it and at least draw
    EXPECT_EQ(minimax.move_value(start, 0), 0.0);
    EXPECT_EQ(minimax.move_value(start, 3), 0.0);
}

TEST(TestBoardGames, MinimaxSolvesTicTacToe)
{
    Minimax<TicTacToe> minimax;
    const TicTacToe start;
    EXPECT_EQ(minimax.value(start), 0.0);
    // every first move draws with best play
    EXPECT_EQ(minimax.best_moves(start).size(), 9u);
    // 5,478 positions can be reached, 958 of them with the game over
    EXPECT_EQ(minimax.n_solved(), 5478u - 958u);
    // X in opposite corners, O in the centre and an edge: X must block, and it is a draw
    EXPECT_EQ(minimax.value(play<TicTacToe>({0, 4, 8, 1})), 0.0);
    // after X takes a corner and O an edge next to it, X wins
    EXPECT_EQ(minimax.value(play<TicTacToe>({0, 1})), 1.0);
    // a game that is over has its outcome as its value
    EXPECT_EQ(minimax.value(play<TicTacToe>({0, 3, 1, 4, 2})), -1.0);
}

TEST(TestBoardGames, PlayGameReportsTheOutcomeForTheFirstPlayer)
{
    Script x{{0, 1, 2}};
    Script o{{3, 4}};
    EXPECT_EQ(play_game(TicTacToe(), x, o), 1.0);
    Script x2{{0, 1, 8}};
    Script o2{{3, 4, 5}};
    EXPECT_EQ(play_game(TicTacToe(), x2, o2), -1.0);
}

TEST(TestBoardGames, MinimaxNeverLoses)
{
    MinimaxPlayer<TicTacToe> perfect(1);
    RandomPlayer<TicTacToe> random(2);
    const auto first = play_match(TicTacToe(), perfect, random, 200);
    const auto second = play_match(TicTacToe(), random, perfect, 200);
    EXPECT_EQ(first.losses, 0u);
    EXPECT_EQ(second.wins, 0u);
    EXPECT_EQ(first.n_games(), 200u);
    // and it wins most games against a random player
    EXPECT_GT(first.wins, 150u);

    MinimaxPlayer<TicTacToe> other(3);
    const MatchResult both = play_match(TicTacToe(), perfect, other, 50);
    EXPECT_EQ(both.draws, 50u);

    MinimaxPlayer<Connect2Game> c2_perfect(1);
    RandomPlayer<Connect2Game> c2_random(2);
    EXPECT_EQ(play_match(Connect2Game(), c2_perfect, c2_random, 100).wins, 100u);
}
