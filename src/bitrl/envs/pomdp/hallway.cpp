#include "bitrl/envs/pomdp/hallway.h"

#include <stdexcept>

namespace bitrl
{
namespace envs::pomdp
{

const std::string Hallway::name = "Hallway";

const std::vector<std::string> Hallway::DEFAULT_MAP = {
    "#########", //
    "#.......#", //
    "#.#.#.#.#", //
    "#.#.#G#.#", //
    "#########",
};

Hallway::Hallway() : base_type(name) {}

void Hallway::make(const std::string &version,
                   const std::unordered_map<std::string, std::any> &make_options,
                   const std::unordered_map<std::string, std::any> &reset_options)
{
    auto map = option_<std::vector<std::string>>(make_options, "map", DEFAULT_MAP);
    const auto move_probability = option_<real_t>(make_options, "move_probability", 0.9);
    const auto noise = option_<real_t>(make_options, "sensor_noise", 0.1);
    const auto discount = option_<real_t>(make_options, "discount", 0.95);
    if (!(move_probability > 0.0 && move_probability <= 1.0))
    {
        throw std::invalid_argument("Hallway: move_probability must be in (0, 1]");
    }
    if (!(noise >= 0.0 && noise <= 0.5))
    {
        throw std::invalid_argument("Hallway: sensor_noise must be in [0, 0.5]");
    }

    // the cells
    if (map.empty())
    {
        throw std::invalid_argument("Hallway: the map is empty");
    }
    const auto n_rows = static_cast<uint_t>(map.size());
    const auto n_cols = static_cast<uint_t>(map.front().size());
    std::vector<std::vector<long>> index(n_rows, std::vector<long>(n_cols, -1));
    std::vector<std::pair<uint_t, uint_t>> cells;
    std::vector<char> goal;
    for (uint_t r = 0; r < n_rows; ++r)
    {
        if (map[r].size() != n_cols)
        {
            throw std::invalid_argument("Hallway: the rows of the map must have the same length");
        }
        for (uint_t c = 0; c < n_cols; ++c)
        {
            const char ch = map[r][c];
            if (ch == '#')
            {
                continue;
            }
            if (ch != '.' && ch != 'G')
            {
                throw std::invalid_argument(std::string("Hallway: unknown map cell '") + ch + "'");
            }
            index[r][c] = static_cast<long>(cells.size());
            cells.emplace_back(r, c);
            goal.push_back(ch == 'G');
        }
    }
    const auto n_states = static_cast<uint_t>(cells.size());
    uint_t n_goals = 0;
    for (const auto g : goal)
    {
        n_goals += g ? 1 : 0;
    }
    if (n_goals == 0 || n_goals == n_states)
    {
        throw std::invalid_argument("Hallway: the map needs a goal cell and a free cell");
    }

    // the cell a move goes to, or -1 for a wall
    const int dr[4] = {-1, 0, 1, 0};
    const int dc[4] = {0, 1, 0, -1};
    auto neighbour = [&](uint_t s, uint_t a) -> long
    {
        const long r = static_cast<long>(cells[s].first) + dr[a];
        const long c = static_cast<long>(cells[s].second) + dc[a];
        if (r < 0 || c < 0 || r >= static_cast<long>(n_rows) || c >= static_cast<long>(n_cols))
        {
            return -1;
        }
        return index[r][c];
    };

    std::vector<uint_t> walls(n_states, 0);
    for (uint_t s = 0; s < n_states; ++s)
    {
        for (uint_t a = 0; a < 4; ++a)
        {
            if (neighbour(s, a) < 0)
            {
                walls[s] |= 1u << a;
            }
        }
    }

    DiscretePOMDPModel model(n_states, 4, 17, discount);

    // the agent starts in a free cell, any of them with the same probability
    std::vector<real_t> start(n_states, 0.0);
    for (uint_t s = 0; s < n_states; ++s)
    {
        start[s] = goal[s] ? 0.0 : 1.0 / static_cast<real_t>(n_states - n_goals);
    }
    model.set_initial_belief(std::move(start));

    for (uint_t s = 0; s < n_states; ++s)
    {
        // what the agent senses in s: each of the four bits wrong with probability noise
        for (uint_t o = 0; o < 16; ++o)
        {
            real_t p = goal[s] ? 0.0 : 1.0;
            for (uint_t bit = 0; bit < 4 && p > 0.0; ++bit)
            {
                const bool right = ((o >> bit) & 1u) == ((walls[s] >> bit) & 1u);
                p *= right ? 1.0 - noise : noise;
            }
            model.set_initial_observation(s, o, p);
            for (uint_t a = 0; a < 4; ++a)
            {
                model.set_observation(a, s, o, p);
            }
        }
        if (goal[s])
        {
            model.set_initial_observation(s, AT_GOAL, 1.0);
            for (uint_t a = 0; a < 4; ++a)
            {
                model.set_observation(a, s, AT_GOAL, 1.0);
            }
            model.set_terminal(s);
            continue;
        }

        for (uint_t a = 0; a < 4; ++a)
        {
            const long to = neighbour(s, a);
            if (to < 0)
            {
                model.set_transition(s, a, s, 1.0);
                continue;
            }
            const auto s_next = static_cast<uint_t>(to);
            model.set_transition(s, a, s_next, move_probability);
            model.set_transition(s, a, s, 1.0 - move_probability);
            if (goal[s_next])
            {
                model.set_reward(s, a, s_next, GOAL_REWARD);
            }
        }
    }

    make_(version, make_options, reset_options, std::move(model), 100);
    map_ = std::move(map);
    cells_ = std::move(cells);
    walls_ = std::move(walls);
    goals_ = std::move(goal);
}

} // namespace envs::pomdp
} // namespace bitrl
