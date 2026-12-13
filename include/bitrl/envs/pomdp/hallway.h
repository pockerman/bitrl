#ifndef BITRL_ENVS_POMDP_HALLWAY_H
#define BITRL_ENVS_POMDP_HALLWAY_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_env.h"

#include <any>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief A maze in which the agent sees only the walls around it, in the spirit of the
/// hallway problems of Littman, Cassandra and Kaelbling, "Learning policies for partially
/// observable environments: scaling up", ICML 1995.
///
/// The agent starts in a free cell drawn at random, and does not know which. It moves north,
/// east, south or west, and gets there with probability `move_probability`, 0.9, else stays
/// where it is; a move into a wall leaves it where it is. Reaching a goal cell gives 1 and ends
/// the episode. Every step the agent senses, for each of the four directions, whether there is
/// a wall next to it, and each of the four senses is wrong with probability `sensor_noise`,
/// 0.1. Many cells look the same, so the agent must work out where it is from how what it sees
/// changes as it moves.
///
/// The map is a list of rows of the same length: `#` a wall, `.` a free cell and `G` a goal.
/// Outside the map is wall. The default map is
///
///     #########
///     #.......#
///     #.#.#.#.#
///     #.#.#G#.#
///     #########
///
/// - states: the free and goal cells, row by row; the goal cells are terminal
/// - actions: NORTH, EAST, SOUTH, WEST
/// - observations: the walls sensed, a bit each, NORTH_WALL | EAST_WALL | SOUTH_WALL |
///   WEST_WALL, from 0 to 15; and AT_GOAL, 16, in a goal cell
///
/// make() options: `map` (std::vector<std::string>), `move_probability` (real_t, in (0, 1]),
/// `sensor_noise` (real_t, in [0, 0.5]), `discount` (real_t, default 0.95) and `max_steps`
/// (uint_t, default 100).
///
class Hallway final : public DiscretePOMDPEnv<17, 4>
{
  public:
    typedef DiscretePOMDPEnv<17, 4> base_type;

    static const std::string name;

    // actions
    static constexpr uint_t NORTH = 0;
    static constexpr uint_t EAST = 1;
    static constexpr uint_t SOUTH = 2;
    static constexpr uint_t WEST = 3;

    // the bits of an observation
    static constexpr uint_t NORTH_WALL = 1;
    static constexpr uint_t EAST_WALL = 2;
    static constexpr uint_t SOUTH_WALL = 4;
    static constexpr uint_t WEST_WALL = 8;

    // the observation in a goal cell
    static constexpr uint_t AT_GOAL = 16;

    static constexpr real_t GOAL_REWARD = 1.0;

    ///
    /// \brief The default map
    ///
    static const std::vector<std::string> DEFAULT_MAP;

    Hallway();

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override;

    const std::vector<std::string> &map() const noexcept { return map_; }

    ///
    /// \brief The cell of state `s`: its row and column in the map
    ///
    std::pair<uint_t, uint_t> cell(uint_t s) const { return cells_.at(s); }

    ///
    /// \brief The walls around state `s`, as the agent senses them without noise: the
    /// observation in `s`
    ///
    uint_t walls(uint_t s) const { return walls_.at(s); }

    ///
    /// \brief Whether state `s` is a goal cell
    ///
    bool is_goal(uint_t s) const { return goals_.at(s) != 0; }

  private:
    std::vector<std::string> map_;
    std::vector<std::pair<uint_t, uint_t>> cells_;
    std::vector<uint_t> walls_;
    std::vector<char> goals_;
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_HALLWAY_H
