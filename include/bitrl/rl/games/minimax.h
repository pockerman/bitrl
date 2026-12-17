#ifndef BITRL_RL_GAMES_MINIMAX_H
#define BITRL_RL_GAMES_MINIMAX_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/two_player_game.h"

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace bitrl
{
namespace rl::games
{

///
/// \brief The exact value of the positions of a small two-player game, by minimax in its negamax
/// form: the value of a position for the player to move is the best, over the legal moves, of
/// minus the value of the position the move leads to
///
/// Values are -1 (the player to move loses with best play on both sides), 0 (a draw) or +1 (a
/// win). Every position searched is stored by its key, so each is solved once, and a search from
/// the start solves every position the game can reach: those of tic-tac-toe, 4,520 where the game
/// goes on, take a few milliseconds.
/// Games with many more positions are out of its reach.
///
template <envs::board_games::two_player_game Game> class Minimax
{
  public:
    ///
    /// \brief The value of a position for the player to move
    ///
    real_t value(const Game &game)
    {
        if (game.is_over())
        {
            return game.outcome();
        }
        const auto key = game.key();
        if (const auto found = values_.find(key); found != values_.end())
        {
            return found->second;
        }
        real_t best = -2.0;
        for (const auto move : game.legal_moves())
        {
            best = std::max(best, move_value(game, move));
        }
        values_.emplace(key, best);
        return best;
    }

    ///
    /// \brief The value of a legal move for the player who makes it
    ///
    real_t move_value(const Game &game, uint_t move)
    {
        if (!game.is_legal(move))
        {
            throw std::logic_error("Minimax: the move is not legal");
        }
        auto next = game;
        next.play(move);
        return -value(next);
    }

    ///
    /// \brief Every legal move that keeps the position's value; empty when the game is over
    ///
    std::vector<uint_t> best_moves(const Game &game)
    {
        std::vector<uint_t> best;
        if (game.is_over())
        {
            return best;
        }
        const auto target = value(game);
        for (const auto move : game.legal_moves())
        {
            if (move_value(game, move) == target)
            {
                best.push_back(move);
            }
        }
        return best;
    }

    ///
    /// \brief The number of positions solved so far, those where the game was over not counted
    ///
    std::size_t n_solved() const noexcept { return values_.size(); }

  private:
    std::unordered_map<std::uint64_t, real_t> values_;
};

} // namespace rl::games
} // namespace bitrl

#endif // BITRL_RL_GAMES_MINIMAX_H
