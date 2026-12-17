#ifndef BITRL_ENVS_BOARD_GAMES_TWO_PLAYER_GAME_H
#define BITRL_ENVS_BOARD_GAMES_TWO_PLAYER_GAME_H

#include "bitrl/base/bitrl_types.h"

#include <concepts>
#include <cstdint>
#include <vector>

namespace bitrl
{
namespace envs::board_games
{

///
/// \brief A two-player, zero-sum, deterministic game of perfect information, in which the players
/// take turns, seen from the player to move
///
/// A position is a value: copying it copies the game, and play() changes only the copy. The moves
/// are numbered 0 to n_moves() - 1, the same numbers in every position; legal_moves() lists those
/// that may be played now. When the game is over, outcome() is the result for the player who would
/// move next: -1 if the other player won with the last move, 0 for a draw. player() is 0 when the
/// player who moved first is to move and 1 otherwise; key() is different for every position, so
/// that searches can store what they found about one.
///
template <typename G>
concept two_player_game = std::copyable<G> && requires(const G game, G next, uint_t move)
{
    {
        G::n_moves()
        } -> std::convertible_to<uint_t>;
    {
        game.legal_moves()
        } -> std::convertible_to<std::vector<uint_t>>;
    {
        game.is_legal(move)
        } -> std::convertible_to<bool>;
    {next.play(move)};
    {
        game.is_over()
        } -> std::convertible_to<bool>;
    {
        game.outcome()
        } -> std::convertible_to<real_t>;
    {
        game.player()
        } -> std::convertible_to<uint_t>;
    {
        game.key()
        } -> std::convertible_to<std::uint64_t>;
};

} // namespace envs::board_games
} // namespace bitrl

#endif // BITRL_ENVS_BOARD_GAMES_TWO_PLAYER_GAME_H
