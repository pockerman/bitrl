#ifndef BITRL_ENVS_IRL_FEATURE_GRID_WORLD_H
#define BITRL_ENVS_IRL_FEATURE_GRID_WORLD_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/env_base.h"
#include "bitrl/envs/env_types.h"
#include "bitrl/envs/time_step.h"

#include <algorithm>
#include <any>
#include <array>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace bitrl
{
namespace envs::irl
{

///
/// \brief A grid of terrain with known dynamics and a reward made of the features of its cells:
/// the environment of the inverse reinforcement learning examples.
///
/// Every cell is road (`.`), grass (`g`), water (`w`), a start (`S`, which is road), the goal
/// (`G`) or a wall (`#`). A cell has four features, one-hot: road, grass, water and goal; a wall
/// has none. The true reward of a
/// step is the reward of the cell it enters, linear in that cell's features,
/// \f$R(s') = w^\top \phi(s')\f$, with the weights of the `weights` make() option. By default
/// road costs 0.05, grass 0.3, water 1, and the goal gives 1, so the agent goes to the goal along
/// the roads, through grass when the detour is long, and through water only when it must.
///
/// The agent moves north, east, south or west. With probability `slip` it moves to one side of
/// the way it chose instead, either side with the same probability. A move off the grid or into
/// a wall leaves it where it is, so walls change the dynamics and not the reward. The goal ends the
/// episode, and so does the `max_steps` make() option, with
/// `"truncated"` true in the information of the last time step. Only the last time step of an
/// episode has `"truncated"` in its information. An episode starts on a start cell drawn at
/// random.
///
/// The dynamics are known: p() gives the outcomes of an action, as value iteration reads them, and
/// features() the features of every cell, as inverse RL reads them. A goal cell is terminal and
/// has no outcomes, and so has a wall, which is never entered.
///
/// reset(seed) starts the same episode for the same seed, on every platform: the random numbers
/// come from a std::mt19937_64 and are turned into probabilities without the standard
/// distributions. The environment can be copied, the random numbers with it.
///
/// The make() options:
/// - `"map"`, a std::vector<std::string> of `NRows` rows of `NCols` cells, at least one start and
///   one goal; by default all road, with the start in the top left corner and the goal in the
///   bottom right one;
/// - `"slip"`, a real_t in [0, 1), 0.1 by default;
/// - `"weights"`, a std::vector<real_t> of the four weights of the true reward;
/// - `"max_steps"`, a uint_t, 4 times the number of cells by default.
///
template <uint_t NRows, uint_t NCols>
class FeatureGridWorld final : public EnvBase<TimeStep<uint_t>, ScalarDiscreteEnv<NRows * NCols, 4>>
{
  public:
    static_assert(NRows > 0 && NCols > 0, "the grid needs at least one cell");

    typedef EnvBase<TimeStep<uint_t>, ScalarDiscreteEnv<NRows * NCols, 4>> base_type;
    typedef typename base_type::time_step_type time_step_type;
    typedef typename base_type::state_space_type state_space_type;
    typedef typename base_type::action_space_type action_space_type;
    typedef typename base_type::action_type action_type;
    typedef typename base_type::state_type state_type;

    ///
    /// \brief The outcomes of an action: probability, next state, reward and whether the next
    /// state ends the episode
    ///
    typedef std::vector<std::tuple<real_t, uint_t, real_t, bool>> dynamics_type;

    static constexpr uint_t N_ROWS = NRows;
    static constexpr uint_t N_COLS = NCols;
    static constexpr uint_t N_STATES = NRows * NCols;
    static constexpr uint_t N_ACTIONS = 4;
    static constexpr uint_t N_FEATURES = 4;

    /// The actions
    static constexpr uint_t NORTH = 0;
    static constexpr uint_t EAST = 1;
    static constexpr uint_t SOUTH = 2;
    static constexpr uint_t WEST = 3;

    /// The features of a cell
    static constexpr uint_t ROAD = 0;
    static constexpr uint_t GRASS = 1;
    static constexpr uint_t WATER = 2;
    static constexpr uint_t GOAL = 3;

    ///
    /// \brief The weights of the true reward when make() is not given any
    ///
    static std::vector<real_t> default_weights() { return {-0.05, -0.3, -1.0, 1.0}; }

    FeatureGridWorld() : base_type("0", "FeatureGridWorld") {}

    ///
    /// \brief Make the grid from the options above. Throws std::invalid_argument for a map of the
    /// wrong size, an unknown cell, a map without a start or a goal, a slip outside [0, 1),
    /// weights that are not four, or a max_steps of 0.
    ///
    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override;

    void close() override { base_type::close(); }

    time_step_type reset() override { return reset(this->next_reset_seed_()); }

    ///
    /// \brief Start an episode on a start cell drawn with `seed`
    ///
    time_step_type reset(uint_t seed);

    ///
    /// \brief Move. Throws std::logic_error after the episode has ended, and std::invalid_argument
    /// for an action that does not exist.
    ///
    time_step_type step(const action_type &action) override;

    uint_t n_states() const noexcept { return N_STATES; }
    uint_t n_actions() const noexcept { return N_ACTIONS; }
    uint_t n_features() const noexcept { return N_FEATURES; }

    ///
    /// \brief The outcomes of `action` in state `s`, as value iteration reads them. The reward of
    /// an outcome is the true reward of the cell it enters. A terminal state has none.
    ///
    const dynamics_type &p(uint_t s, uint_t action) const
    {
        return dynamics_.at(index_(s, action));
    }

    ///
    /// \brief The features of every cell, a row a state
    ///
    const DynMat<real_t> &features() const noexcept { return features_; }

    ///
    /// \brief The weights of the true reward
    ///
    const DynVec<real_t> &weights() const noexcept { return weights_; }

    ///
    /// \brief The true reward of entering every cell
    ///
    DynVec<real_t> rewards() const { return (features_ * weights_.transpose()).transpose(); }

    ///
    /// \brief Whether `s` ends the episode: the goal does
    ///
    bool is_terminal(uint_t s) const { return cell(s) == 'G'; }

    ///
    /// \brief The probability that an episode starts in every cell
    ///
    const DynVec<real_t> &start_distribution() const noexcept { return start_distribution_; }

    ///
    /// \brief The cell of state `s`, as the map writes it
    ///
    char cell(uint_t s) const { return map_.at(row(s)).at(col(s)); }

    const std::vector<std::string> &map() const noexcept { return map_; }
    static uint_t row(uint_t s) noexcept { return s / NCols; }
    static uint_t col(uint_t s) noexcept { return s % NCols; }
    static uint_t state(uint_t row, uint_t col) noexcept { return row * NCols + col; }

    real_t slip() const noexcept { return slip_; }
    uint_t max_steps() const noexcept { return max_steps_; }
    uint_t n_steps() const noexcept { return n_steps_; }

    ///
    /// \brief The cell the agent is in
    ///
    uint_t position() const noexcept { return state_; }

  private:
    template <typename T>
    static T option_(const std::unordered_map<std::string, std::any> &options,
                     const std::string &name, const T &value)
    {
        const auto itr = options.find(name);
        return itr == options.end() ? value : std::any_cast<T>(itr->second);
    }

    static std::vector<std::string> default_map_();
    static std::size_t index_(uint_t s, uint_t a) noexcept
    {
        return static_cast<std::size_t>(s) * N_ACTIONS + a;
    }

    /// The cell a move from `s` in direction `direction` reaches
    static uint_t move_(uint_t s, uint_t direction) noexcept;

    // the move, unless it enters a wall
    uint_t walled_move_(uint_t s, uint_t direction) const
    {
        const auto next = move_(s, direction);
        return cell(next) == '#' ? s : next;
    }

    /// The two directions to the sides of `direction`
    static std::array<uint_t, 2> sides_(uint_t direction) noexcept
    {
        return {(direction + 1) % N_ACTIONS, (direction + 3) % N_ACTIONS};
    }

    void build_dynamics_();

    /// A uniform number in [0, 1), the same on every platform
    real_t uniform_() { return static_cast<real_t>(rng_() >> 11) * 0x1.0p-53; }

    void check_created_(const char *what) const
    {
        if (!this->is_created())
        {
            throw std::logic_error(this->env_name() + ": call make() before " + what);
        }
    }

    std::vector<std::string> map_;
    DynMat<real_t> features_;
    DynVec<real_t> weights_;
    DynVec<real_t> start_distribution_;
    std::vector<uint_t> starts_;
    std::vector<dynamics_type> dynamics_;
    real_t slip_{0.1};
    uint_t max_steps_{0};
    uint_t state_{0};
    uint_t n_steps_{0};
    bool finished_{true};
    std::mt19937_64 rng_;
};

template <uint_t NRows, uint_t NCols>
std::vector<std::string> FeatureGridWorld<NRows, NCols>::default_map_()
{
    std::vector<std::string> map(NRows, std::string(NCols, '.'));
    map.front().front() = 'S';
    map.back().back() = 'G';
    return map;
}

template <uint_t NRows, uint_t NCols>
uint_t FeatureGridWorld<NRows, NCols>::move_(uint_t s, uint_t direction) noexcept
{
    const auto r = row(s);
    const auto c = col(s);
    switch (direction)
    {
    case NORTH:
        return r == 0 ? s : state(r - 1, c);
    case EAST:
        return c + 1 == NCols ? s : state(r, c + 1);
    case SOUTH:
        return r + 1 == NRows ? s : state(r + 1, c);
    default:
        return c == 0 ? s : state(r, c - 1);
    }
}

template <uint_t NRows, uint_t NCols>
void FeatureGridWorld<NRows, NCols>::make(
    const std::string &version, const std::unordered_map<std::string, std::any> &make_options,
    const std::unordered_map<std::string, std::any> &reset_options)
{
    auto map = option_<std::vector<std::string>>(make_options, "map", default_map_());
    const auto slip = option_<real_t>(make_options, "slip", 0.1);
    const auto weights = option_<std::vector<real_t>>(make_options, "weights", default_weights());
    const auto max_steps = option_<uint_t>(make_options, "max_steps", 4 * N_STATES);

    const auto fail = [this](const std::string &what)
    { throw std::invalid_argument(this->env_name() + ": " + what); };

    if (map.size() != NRows)
    {
        fail("the map needs " + std::to_string(NRows) + " rows");
    }
    for (const auto &line : map)
    {
        if (line.size() != NCols)
        {
            fail("every row of the map needs " + std::to_string(NCols) + " cells");
        }
    }
    if (!(slip >= 0.0 && slip < 1.0))
    {
        fail("slip must be in [0, 1)");
    }
    if (weights.size() != N_FEATURES)
    {
        fail("the reward needs " + std::to_string(N_FEATURES) + " weights");
    }
    if (max_steps == 0)
    {
        fail("max_steps must be positive");
    }

    DynMat<real_t> features = DynMat<real_t>::Zero(N_STATES, N_FEATURES);
    std::vector<uint_t> starts;
    bool has_goal = false;
    for (uint_t s = 0; s < N_STATES; ++s)
    {
        switch (map[row(s)][col(s)])
        {
        case 'S':
            starts.push_back(s);
            features(s, ROAD) = 1.0;
            break;
        case '.':
            features(s, ROAD) = 1.0;
            break;
        case 'g':
            features(s, GRASS) = 1.0;
            break;
        case 'w':
            features(s, WATER) = 1.0;
            break;
        case '#':
            break;
        case 'G':
            has_goal = true;
            features(s, GOAL) = 1.0;
            break;
        default:
            fail(std::string("unknown cell '") + map[row(s)][col(s)] + "'");
        }
    }
    if (starts.empty() || !has_goal)
    {
        fail("the map needs a start and a goal");
    }

    base_type::make(version, make_options, reset_options);
    map_ = std::move(map);
    features_ = std::move(features);
    weights_ = DynVec<real_t>(N_FEATURES);
    for (uint_t k = 0; k < N_FEATURES; ++k)
    {
        weights_[k] = weights[k];
    }
    starts_ = std::move(starts);
    start_distribution_ = DynVec<real_t>::Zero(N_STATES);
    for (const auto s : starts_)
    {
        start_distribution_[s] = 1.0 / static_cast<real_t>(starts_.size());
    }
    slip_ = slip;
    max_steps_ = max_steps;
    finished_ = true;
    build_dynamics_();
    this->make_created_();
}

template <uint_t NRows, uint_t NCols> void FeatureGridWorld<NRows, NCols>::build_dynamics_()
{
    const auto r = rewards();
    dynamics_.assign(N_STATES * N_ACTIONS, dynamics_type());
    for (uint_t s = 0; s < N_STATES; ++s)
    {
        if (is_terminal(s) || cell(s) == '#')
        {
            continue;
        }
        for (uint_t a = 0; a < N_ACTIONS; ++a)
        {
            auto &outcomes = dynamics_[index_(s, a)];
            const auto add = [&](uint_t next, real_t prob)
            {
                if (prob <= 0.0)
                {
                    return;
                }
                for (auto &outcome : outcomes)
                {
                    if (std::get<1>(outcome) == next)
                    {
                        std::get<0>(outcome) += prob;
                        return;
                    }
                }
                outcomes.emplace_back(prob, next, r[next], is_terminal(next));
            };
            const auto sides = sides_(a);
            add(walled_move_(s, a), 1.0 - slip_);
            add(walled_move_(s, sides[0]), 0.5 * slip_);
            add(walled_move_(s, sides[1]), 0.5 * slip_);
        }
    }
}

template <uint_t NRows, uint_t NCols>
typename FeatureGridWorld<NRows, NCols>::time_step_type
FeatureGridWorld<NRows, NCols>::reset(uint_t seed)
{
    check_created_("reset()");
    rng_.seed(static_cast<std::mt19937_64::result_type>(seed));
    const auto k = static_cast<std::size_t>(uniform_() * static_cast<real_t>(starts_.size()));
    state_ = starts_[std::min(k, starts_.size() - 1)];
    n_steps_ = 0;
    finished_ = false;
    this->get_current_time_step_() = time_step_type(TimeStepTp::FIRST, 0.0, state_, 1.0);
    return this->get_current_time_step_();
}

template <uint_t NRows, uint_t NCols>
typename FeatureGridWorld<NRows, NCols>::time_step_type
FeatureGridWorld<NRows, NCols>::step(const action_type &action)
{
    check_created_("step()");
    if (finished_)
    {
        throw std::logic_error(this->env_name() + ": the episode has ended, call reset()");
    }
    if (action >= N_ACTIONS)
    {
        throw std::invalid_argument(this->env_name() + ": no action " + std::to_string(action));
    }

    // the way the agent chose, or with probability slip one of the two sides
    const auto u = uniform_();
    auto direction = action;
    if (u >= 1.0 - slip_)
    {
        direction = sides_(action)[u < 1.0 - 0.5 * slip_ ? 0 : 1];
    }
    state_ = walled_move_(state_, direction);
    ++n_steps_;

    const auto r = features_.row(state_).dot(weights_);
    const bool terminal = is_terminal(state_);
    const bool truncated = !terminal && n_steps_ >= max_steps_;
    finished_ = terminal || truncated;
    if (finished_)
    {
        this->get_current_time_step_() =
            time_step_type(TimeStepTp::LAST, r, state_, 1.0, {{"truncated", std::any(truncated)}});
    }
    else
    {
        this->get_current_time_step_() = time_step_type(TimeStepTp::MID, r, state_, 1.0);
    }
    return this->get_current_time_step_();
}

} // namespace envs::irl
} // namespace bitrl

#endif // BITRL_ENVS_IRL_FEATURE_GRID_WORLD_H
