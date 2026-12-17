// Two small board games solved exactly by minimax: the yardstick the AlphaZero examples are
// measured against.
//
// 1. Connect2: the value of each first move. The first player wins by starting in the middle.
// 2. Tic-tac-toe: the number of positions, the value of every first move, and the value of each
//    reply to a first move in the corner: only one of them does not lose.
// 3. Matches between a random player and the perfect minimax player, in both games and both
//    orders: how often a random player wins, and that the perfect player never loses.

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/mnk_game.h"
#include "bitrl/rl/games/minimax.h"
#include "bitrl/rl/games/players.h"

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

namespace
{

using bitrl::real_t;
using bitrl::uint_t;
using bitrl::envs::board_games::Connect2Game;
using bitrl::envs::board_games::TicTacToe;
using bitrl::rl::games::MatchResult;
using bitrl::rl::games::Minimax;
using bitrl::rl::games::MinimaxPlayer;
using bitrl::rl::games::play_match;
using bitrl::rl::games::RandomPlayer;

const char *verdict(real_t value) { return value > 0.0 ? "win" : value < 0.0 ? "loss" : "draw"; }

// the value of every legal move, for the player who makes it, on the board's own layout
template <typename Game> void print_move_values(Minimax<Game> &minimax, const Game &game)
{
    for (uint_t r = 0; r < Game::n_rows(); ++r)
    {
        std::printf("   ");
        for (uint_t c = 0; c < Game::n_columns(); ++c)
        {
            const uint_t move = r * Game::n_columns() + c;
            if (game.is_legal(move))
            {
                std::printf(" %5s", verdict(minimax.move_value(game, move)));
            }
            else
            {
                // the stone already there
                std::printf(" %5s", game.cell(move) == Game::Cell::FIRST ? "x" : "o");
            }
        }
        std::printf("\n");
    }
}

void print_match(const char *first, const char *second, const MatchResult &result)
{
    const real_t n = static_cast<real_t>(result.n_games());
    std::printf("  %-8s first, %-8s second: first won %5.1f%%, drew %5.1f%%, lost %5.1f%%\n", first,
                second, 100.0 * result.wins / n, 100.0 * result.draws / n,
                100.0 * result.losses / n);
}

template <typename Game> void matches(uint_t n_games)
{
    RandomPlayer<Game> random(1);
    RandomPlayer<Game> other_random(2);
    MinimaxPlayer<Game> perfect(3);
    MinimaxPlayer<Game> other_perfect(4);
    const Game start;
    print_match("random", "random", play_match(start, random, other_random, n_games));
    print_match("minimax", "random", play_match(start, perfect, random, n_games));
    print_match("random", "minimax", play_match(start, random, perfect, n_games));
    print_match("minimax", "minimax", play_match(start, perfect, other_perfect, n_games));
}

} // namespace

int main(int argc, char **argv)
{
    uint_t n_games = 10000;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option(argv[i]);
        if (option == "--games")
        {
            n_games = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }

    std::printf("Connect2: four cells in a row, two side by side win\n");
    Minimax<Connect2Game> connect2;
    const Connect2Game connect2_start;
    std::printf("  value for the first player: %s\n", verdict(connect2.value(connect2_start)));
    std::printf("  the value of each first move:\n");
    print_move_values(connect2, connect2_start);

    std::printf("\nTic-tac-toe\n");
    Minimax<TicTacToe> tic_tac_toe;
    const TicTacToe start;
    std::printf("  value for the first player: %s\n", verdict(tic_tac_toe.value(start)));
    std::printf("  positions where the game goes on: %zu\n", tic_tac_toe.n_solved());
    std::printf("  the value of each first move:\n");
    print_move_values(tic_tac_toe, start);
    TicTacToe corner;
    corner.play(0);
    std::printf("  after x in a corner, the value of each reply for o:\n");
    print_move_values(tic_tac_toe, corner);

    std::printf("\nMatches of %lu games, the result for the player who moved first\n",
                static_cast<unsigned long>(n_games));
    std::printf("Connect2\n");
    matches<Connect2Game>(n_games);
    std::printf("Tic-tac-toe\n");
    matches<TicTacToe>(n_games);
    return 0;
}
