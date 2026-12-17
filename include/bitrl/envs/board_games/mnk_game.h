#ifndef BITRL_ENVS_BOARD_GAMES_MNK_GAME_H
#define BITRL_ENVS_BOARD_GAMES_MNK_GAME_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/two_player_game.h"

#include <array>
#include <cstdint>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace bitrl
{
namespace envs::board_games
{

///
/// \brief An m,n,k-game: on a board of M rows and N columns the players take turns to put a stone
/// in an empty cell, and the first with K stones in a line, across, down or diagonally, wins. A
/// full board without such a line is a draw
///
/// Tic-tac-toe is the 3,3,3-game, \ref TicTacToe; the 1,4,2-game, \ref Connect2Game, has the rules
/// of \ref bitrl::envs::connect2::Connect2 "Connect2". Move r * N + c puts a stone in row r and
/// column c. The class satisfies \ref two_player_game.
///
template <uint_t M, uint_t N, uint_t K> class MNKGame
{
  public:
    static_assert(M >= 1 && N >= 1 && K >= 1,
                  "the board needs a cell and a line at least one long");
    static_assert(K <= M || K <= N, "a line of K stones must fit on the board");
    static_assert(M * N <= 39, "key() encodes the board in base 3 in 64 bits");

    ///
    /// \brief What a cell holds: EMPTY, or the stone of the player who moved FIRST or SECOND
    ///
    enum class Cell : std::uint8_t
    {
        EMPTY = 0,
        FIRST = 1,
        SECOND = 2
    };

    ///
    /// \brief The number of rows
    ///
    static constexpr uint_t n_rows() noexcept { return M; }

    ///
    /// \brief The number of columns
    ///
    static constexpr uint_t n_columns() noexcept { return N; }

    ///
    /// \brief The number of stones in a line that wins
    ///
    static constexpr uint_t line_length() noexcept { return K; }

    ///
    /// \brief The number of moves, one a cell
    ///
    static constexpr uint_t n_moves() noexcept { return M * N; }

    ///
    /// \brief The empty board, with the first player to move
    ///
    MNKGame() { cells_.fill(Cell::EMPTY); }

    ///
    /// \brief The cells that are still empty
    ///
    std::vector<uint_t> legal_moves() const
    {
        std::vector<uint_t> moves;
        if (is_over())
        {
            return moves;
        }
        moves.reserve(M * N - n_stones_);
        for (uint_t move = 0; move < M * N; ++move)
        {
            if (cells_[move] == Cell::EMPTY)
            {
                moves.push_back(move);
            }
        }
        return moves;
    }

    ///
    /// \brief True if the game is not over and the cell is on the board and empty
    ///
    bool is_legal(uint_t move) const noexcept
    {
        return !is_over() && move < M * N && cells_[move] == Cell::EMPTY;
    }

    ///
    /// \brief Put the stone of the player to move in a cell. Throws std::logic_error if the move is
    /// not legal
    ///
    void play(uint_t move)
    {
        if (!is_legal(move))
        {
            throw std::logic_error("MNKGame: move " + std::to_string(move) + " is not legal");
        }
        cells_[move] = player() == 0 ? Cell::FIRST : Cell::SECOND;
        ++n_stones_;
        won_ = makes_line(move);
    }

    ///
    /// \brief True if the last move made a line of K stones or filled the board
    ///
    bool is_over() const noexcept { return won_ || n_stones_ == M * N; }

    ///
    /// \brief When the game is over, -1 if the last move won it, which the player to move lost, and
    /// 0 for a draw; 0 while it goes on
    ///
    real_t outcome() const noexcept { return won_ ? -1.0 : 0.0; }

    ///
    /// \brief The player to move: 0 for the player who moved first, 1 for the other
    ///
    uint_t player() const noexcept { return n_stones_ % 2; }

    ///
    /// \brief The player who won, 0 or 1, or 2 if nobody has won (yet)
    ///
    uint_t winner() const noexcept { return won_ ? 1 - player() : 2; }

    ///
    /// \brief The number of stones on the board
    ///
    uint_t n_stones() const noexcept { return n_stones_; }

    ///
    /// \brief What the cell of a move holds
    ///
    Cell cell(uint_t move) const { return cells_.at(move); }

    ///
    /// \brief What the cell in row r and column c holds
    ///
    Cell cell(uint_t r, uint_t c) const { return cells_.at(r * N + c); }

    ///
    /// \brief The size of encode()
    ///
    static constexpr uint_t encoded_size() noexcept { return 2 * M * N; }

    ///
    /// \brief The board seen from the player to move, for a network: two planes of M * N values, a
    /// cell a value, the first 1 where the player to move has a stone and the second 1 where the
    /// opponent has one
    ///
    std::vector<float> encode() const
    {
        std::vector<float> planes(2 * M * N, 0.0f);
        const auto mine = player() == 0 ? Cell::FIRST : Cell::SECOND;
        for (uint_t i = 0; i < M * N; ++i)
        {
            if (cells_[i] != Cell::EMPTY)
            {
                planes[(cells_[i] == mine ? 0 : M * N) + i] = 1.0f;
            }
        }
        return planes;
    }

    ///
    /// \brief The board in base 3, one digit a cell: different for every position, since the
    /// player to move follows from the number of stones
    ///
    std::uint64_t key() const noexcept
    {
        std::uint64_t key = 0;
        for (const auto cell : cells_)
        {
            key = 3 * key + static_cast<std::uint64_t>(cell);
        }
        return key;
    }

    bool operator==(const MNKGame &other) const noexcept { return cells_ == other.cells_; }

  private:
    std::array<Cell, M * N> cells_;
    uint_t n_stones_{0};
    bool won_{false};

    // the number of stones of the same player as in cell (r, c), walking from it by (dr, dc) and
    // not counting the cell itself
    uint_t count(int r, int c, int dr, int dc) const noexcept
    {
        const auto stone = cells_[r * N + c];
        uint_t n = 0;
        for (r += dr, c += dc;
             r >= 0 && r < static_cast<int>(M) && c >= 0 && c < static_cast<int>(N);
             r += dr, c += dc)
        {
            if (cells_[r * N + c] != stone)
            {
                break;
            }
            ++n;
        }
        return n;
    }

    // true if the stone just put in a cell makes a line of K
    bool makes_line(uint_t move) const noexcept
    {
        const int r = static_cast<int>(move / N);
        const int c = static_cast<int>(move % N);
        const int directions[4][2] = {{0, 1}, {1, 0}, {1, 1}, {1, -1}};
        for (const auto &d : directions)
        {
            if (1 + count(r, c, d[0], d[1]) + count(r, c, -d[0], -d[1]) >= K)
            {
                return true;
            }
        }
        return false;
    }
};

///
/// \brief Tic-tac-toe: three in a row on a board of three by three
///
typedef MNKGame<3, 3, 3> TicTacToe;

///
/// \brief Connect2: two side by side on a row of four cells, the rules of
/// \ref bitrl::envs::connect2::Connect2 "Connect2"
///
typedef MNKGame<1, 4, 2> Connect2Game;

static_assert(two_player_game<TicTacToe>);
static_assert(two_player_game<Connect2Game>);

///
/// \brief Write the board, a row a line: X for the first player's stones, O for the second's and .
/// for an empty cell
///
template <uint_t M, uint_t N, uint_t K>
std::ostream &operator<<(std::ostream &out, const MNKGame<M, N, K> &game)
{
    typedef typename MNKGame<M, N, K>::Cell Cell;
    for (uint_t r = 0; r < M; ++r)
    {
        for (uint_t c = 0; c < N; ++c)
        {
            const auto cell = game.cell(r, c);
            out << (cell == Cell::FIRST ? 'X' : cell == Cell::SECOND ? 'O' : '.');
        }
        out << '\n';
    }
    return out;
}

} // namespace envs::board_games
} // namespace bitrl

#endif // BITRL_ENVS_BOARD_GAMES_MNK_GAME_H
