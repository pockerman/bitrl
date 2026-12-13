#include "bitrl/envs/pomdp/t_maze.h"

#include <stdexcept>
#include <utility>
#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

const std::string TMaze::name = "TMaze";

TMaze::TMaze() : base_type(name) {}

void TMaze::make(const std::string &version,
                 const std::unordered_map<std::string, std::any> &make_options,
                 const std::unordered_map<std::string, std::any> &reset_options)
{
    const auto length = option_<uint_t>(make_options, "length", 10);
    if (length == 0)
    {
        throw std::invalid_argument("TMaze: length must be at least 1");
    }
    const auto discount = option_<real_t>(make_options, "discount", 0.98);

    const uint_t terminal = 2 * (length + 1);
    DiscretePOMDPModel model(terminal + 1, 4, 4, discount);

    // the agent starts at the sign, and the goal is north or south with the same probability
    std::vector<real_t> start(terminal + 1, 0.0);
    start[0] = 0.5;
    start[1] = 0.5;
    model.set_initial_belief(std::move(start));

    // what the agent sees in each state
    auto seen = [length](uint_t s)
    {
        const uint_t x = s / 2;
        if (x == 0)
        {
            return s % 2 == 0 ? CUE_NORTH : CUE_SOUTH;
        }
        return x == length ? JUNCTION : CORRIDOR;
    };

    for (uint_t s = 0; s < terminal; ++s)
    {
        const uint_t x = s / 2;
        const uint_t g = s % 2;
        model.set_initial_observation(s, seen(s), 1.0);
        for (uint_t a = 0; a < 4; ++a)
        {
            model.set_observation(a, s, seen(s), 1.0);
        }

        // east and west along the corridor; a wall at either end
        if (x < length)
        {
            model.set_transition(s, EAST, 2 * (x + 1) + g, 1.0);
        }
        else
        {
            model.set_transition(s, EAST, s, 1.0);
            model.set_reward(s, EAST, WALL_REWARD);
        }
        if (x > 0)
        {
            model.set_transition(s, WEST, 2 * (x - 1) + g, 1.0);
        }
        else
        {
            model.set_transition(s, WEST, s, 1.0);
            model.set_reward(s, WEST, WALL_REWARD);
        }

        // north and south end the episode at the junction, and hit a wall anywhere else
        for (const uint_t a : {NORTH, SOUTH})
        {
            if (x == length)
            {
                model.set_transition(s, a, terminal, 1.0);
                const bool goal = (a == NORTH) == (g == 0);
                model.set_reward(s, a, goal ? GOAL_REWARD : WRONG_END_REWARD);
            }
            else
            {
                model.set_transition(s, a, s, 1.0);
                model.set_reward(s, a, WALL_REWARD);
            }
        }
    }

    model.set_terminal(terminal);
    model.set_initial_observation(terminal, JUNCTION, 1.0);
    for (uint_t a = 0; a < 4; ++a)
    {
        model.set_observation(a, terminal, JUNCTION, 1.0);
    }

    make_(version, make_options, reset_options, std::move(model), 100);
    length_ = length;
}

} // namespace envs::pomdp
} // namespace bitrl
