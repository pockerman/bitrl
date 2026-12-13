#ifndef BITRL_ENVS_POMDP_T_MAZE_H
#define BITRL_ENVS_POMDP_T_MAZE_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_env.h"

#include <any>
#include <string>
#include <unordered_map>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief The T-maze of Bakker, "Reinforcement learning with long short-term memory", NeurIPS
/// 2001: a task the agent can solve only if it remembers what it saw at the start.
///
/// The agent starts at the west end of a corridor, `length` steps long. At the east end the
/// corridor meets a north-south one, and the goal is at its north end or at its south end. At
/// the start the agent sees a sign that says which, CUE_NORTH or CUE_SOUTH. In the corridor it
/// sees only CORRIDOR, and at the junction JUNCTION. There it goes north or south, which ends
/// the episode: the goal gives 4, the other end -0.1. A move into a wall costs 0.1 and leaves
/// the agent where it was; every other move is free.
///
/// An agent that acts only on what it sees now reaches the junction without knowing the way,
/// and is right half the time. To be right every time it must carry the sign the length of the
/// corridor.
///
/// - states: 2 x + g, with x the position, 0 at the start and `length` at the junction, and g
///   the goal, 0 north or 1 south; and TERMINAL, 2 (length + 1), after the episode ends
/// - actions: NORTH, EAST, SOUTH, WEST
/// - observations: CUE_NORTH, CUE_SOUTH, CORRIDOR, JUNCTION
///
/// make() options: `length` (uint_t, at least 1, default 10), `discount` (real_t, default 0.98)
/// and `max_steps` (uint_t, default 100).
///
class TMaze final : public DiscretePOMDPEnv<4, 4>
{
  public:
    typedef DiscretePOMDPEnv<4, 4> base_type;

    static const std::string name;

    // actions
    static constexpr uint_t NORTH = 0;
    static constexpr uint_t EAST = 1;
    static constexpr uint_t SOUTH = 2;
    static constexpr uint_t WEST = 3;

    // observations
    static constexpr uint_t CUE_NORTH = 0;
    static constexpr uint_t CUE_SOUTH = 1;
    static constexpr uint_t CORRIDOR = 2;
    static constexpr uint_t JUNCTION = 3;

    // rewards
    static constexpr real_t GOAL_REWARD = 4.0;
    static constexpr real_t WRONG_END_REWARD = -0.1;
    static constexpr real_t WALL_REWARD = -0.1;

    TMaze();

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override;

    ///
    /// \brief The steps from the start to the junction
    ///
    uint_t length() const noexcept { return length_; }

    ///
    /// \brief The state that ends the episode
    ///
    uint_t terminal_state() const noexcept { return 2 * (length_ + 1); }

    ///
    /// \brief The position of the agent in state `s`, from 0 at the start to length() at the
    /// junction; length() + 1 in the terminal state
    ///
    uint_t position(uint_t s) const noexcept { return s / 2; }

    ///
    /// \brief Whether the goal is north in state `s`, which is not the terminal state
    ///
    bool goal_is_north(uint_t s) const noexcept { return s % 2 == 0; }

  private:
    uint_t length_{10};
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_T_MAZE_H
