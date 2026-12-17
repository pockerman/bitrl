#ifndef BITRL_RL_GAMES_PLAYERS_H
#define BITRL_RL_GAMES_PLAYERS_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/two_player_game.h"
#include "bitrl/rl/games/minimax.h"

#include <concepts>
#include <ostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace bitrl
{
namespace rl::games
{

///
/// \brief Something that chooses a legal move in a position of a game that is not over
///
template <typename P, typename Game>
concept game_player = envs::board_games::two_player_game<Game> &&
    requires(P player, const Game &game)
{
    {
        player.select(game)
        } -> std::convertible_to<uint_t>;
};

///
/// \brief Plays a legal move chosen uniformly at random
///
template <envs::board_games::two_player_game Game> class RandomPlayer
{
  public:
    explicit RandomPlayer(uint_t seed = 42) : generator_(seed) {}

    uint_t select(const Game &game)
    {
        const auto moves = game.legal_moves();
        if (moves.empty())
        {
            throw std::logic_error("RandomPlayer: no legal move");
        }
        std::uniform_int_distribution<std::size_t> pick(0, moves.size() - 1);
        return moves[pick(generator_)];
    }

  private:
    std::mt19937 generator_;
};

///
/// \brief A perfect player: plays one of the moves that keep the value of the position by minimax,
/// chosen uniformly at random, so that it never loses a position it can draw or a won position
///
template <envs::board_games::two_player_game Game> class MinimaxPlayer
{
  public:
    explicit MinimaxPlayer(uint_t seed = 42) : generator_(seed) {}

    uint_t select(const Game &game)
    {
        const auto moves = minimax_.best_moves(game);
        if (moves.empty())
        {
            throw std::logic_error("MinimaxPlayer: no legal move");
        }
        std::uniform_int_distribution<std::size_t> pick(0, moves.size() - 1);
        return moves[pick(generator_)];
    }

    ///
    /// \brief The solver, with the positions it has solved so far
    ///
    Minimax<Game> &minimax() noexcept { return minimax_; }

  private:
    Minimax<Game> minimax_;
    std::mt19937 generator_;
};

///
/// \brief Play a game from a position to its end, first and second taking turns with first to
/// move. Returns the outcome for first: +1 if it won, -1 if it lost, 0 for a draw
///
template <envs::board_games::two_player_game Game, game_player<Game> First,
          game_player<Game> Second>
real_t play_game(Game game, First &first, Second &second)
{
    bool first_to_move = true;
    while (!game.is_over())
    {
        game.play(first_to_move ? first.select(game) : second.select(game));
        first_to_move = !first_to_move;
    }
    // outcome() is for the player who would move next
    return first_to_move ? game.outcome() : -game.outcome();
}

///
/// \brief The wins, draws and losses of a player over a series of games
///
struct MatchResult
{
    uint_t wins{0};
    uint_t draws{0};
    uint_t losses{0};

    uint_t n_games() const noexcept { return wins + draws + losses; }
};

inline std::ostream &operator<<(std::ostream &out, const MatchResult &result)
{
    out << result.wins << " won, " << result.draws << " drawn, " << result.losses << " lost";
    return out;
}

///
/// \brief Play n_games games from a position, first always to move, and count them from first's
/// side
///
template <envs::board_games::two_player_game Game, game_player<Game> First,
          game_player<Game> Second>
MatchResult play_match(const Game &start, First &first, Second &second, uint_t n_games)
{
    MatchResult result;
    for (uint_t g = 0; g < n_games; ++g)
    {
        const auto outcome = play_game(start, first, second);
        if (outcome > 0.0)
        {
            ++result.wins;
        }
        else if (outcome < 0.0)
        {
            ++result.losses;
        }
        else
        {
            ++result.draws;
        }
    }
    return result;
}

} // namespace rl::games
} // namespace bitrl

#endif // BITRL_RL_GAMES_PLAYERS_H
