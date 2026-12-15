#ifndef BITRL_RL_IRL_DEMONSTRATIONS_H
#define BITRL_RL_IRL_DEMONSTRATIONS_H

#include "bitrl/base/bitrl_types.h"

#include <concepts>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief One episode of an expert: the states it went through, the actions it took and the
/// rewards it got.
///
/// `states` has one more element than `actions`: the state the episode ended in. `rewards[t]` is
/// the reward of `actions[t]`, the step from `states[t]` to `states[t + 1]`. An inverse RL method
/// does not read the rewards; they are kept to compare the expert with what is learned.
///
template <typename StateType, typename ActionType> struct Trajectory
{
    typedef StateType state_type;
    typedef ActionType action_type;

    std::vector<StateType> states;
    std::vector<ActionType> actions;
    std::vector<real_t> rewards;

    ///
    /// \brief The steps of the episode
    ///
    uint_t n_steps() const noexcept { return actions.size(); }

    ///
    /// \brief The sum of the rewards, undiscounted
    ///
    real_t total_reward() const noexcept
    {
        real_t total = 0.0;
        for (const auto r : rewards)
        {
            total += r;
        }
        return total;
    }
};

namespace detail
{

template <typename T> struct is_std_vector : std::false_type
{
};

template <typename T, typename A> struct is_std_vector<std::vector<T, A>> : std::true_type
{
};

///
/// \brief A state or an action the CSV file can hold: a number, or a std::vector of numbers
///
template <typename T>
concept csv_value = std::is_arithmetic_v<T> ||
    (is_std_vector<T>::value &&std::is_arithmetic_v<typename T::value_type>);

/// The number of columns of a value
template <csv_value T> std::size_t n_columns(const T &value)
{
    if constexpr (std::is_arithmetic_v<T>)
    {
        return 1;
    }
    else
    {
        return value.size();
    }
}

/// Write a number so that reading it back gives the same number
template <typename T> void write_number(std::ostream &out, T x)
{
    if constexpr (std::is_floating_point_v<T>)
    {
        out << std::setprecision(std::numeric_limits<T>::max_digits10) << x;
    }
    else
    {
        out << +x;
    }
}

template <csv_value T> void write_value(std::ostream &out, const T &value)
{
    if constexpr (std::is_arithmetic_v<T>)
    {
        write_number(out, value);
    }
    else
    {
        for (std::size_t i = 0; i < value.size(); ++i)
        {
            if (i > 0)
            {
                out << ',';
            }
            write_number(out, value[i]);
        }
    }
}

template <typename T> T read_number(const std::string &field)
{
    std::istringstream in(field);
    if constexpr (std::is_floating_point_v<T>)
    {
        long double x;
        in >> x;
        if (in.fail())
        {
            throw std::runtime_error("demonstrations: '" + field + "' is not a number");
        }
        return static_cast<T>(x);
    }
    else
    {
        long long x;
        in >> x;
        if (in.fail())
        {
            throw std::runtime_error("demonstrations: '" + field + "' is not a number");
        }
        return static_cast<T>(x);
    }
}

/// Read a value from `n` fields, starting at `first`
template <csv_value T>
T read_value(const std::vector<std::string> &fields, std::size_t first, std::size_t n)
{
    if constexpr (std::is_arithmetic_v<T>)
    {
        return read_number<T>(fields.at(first));
    }
    else
    {
        T value(n);
        for (std::size_t i = 0; i < n; ++i)
        {
            value[i] = read_number<typename T::value_type>(fields.at(first + i));
        }
        return value;
    }
}

inline std::vector<std::string> split_csv_line(const std::string &line)
{
    std::vector<std::string> fields;
    std::string field;
    std::istringstream in(line);
    while (std::getline(in, field, ','))
    {
        fields.push_back(field);
    }
    if (!line.empty() && line.back() == ',')
    {
        fields.emplace_back();
    }
    return fields;
}

/// The names of the columns of a value: `name`, or `name_0`, `name_1`, ...
inline void column_names(std::ostream &out, const std::string &name, std::size_t n, bool vector)
{
    if (!vector)
    {
        out << name;
        return;
    }
    for (std::size_t i = 0; i < n; ++i)
    {
        out << (i > 0 ? "," : "") << name << '_' << i;
    }
}

} // namespace detail

///
/// \brief The demonstrations of an expert: the episodes an inverse RL method learns from.
///
/// They can be recorded from any policy with record_demonstrations(), and saved to and loaded from
/// a CSV file with a row a state:
///
/// @code
/// episode,step,state,action,reward
/// 0,0,0,1,-0.05
/// 0,1,1,2,-0.05
/// 0,2,6,,
/// @endcode
///
/// The last row of an episode holds the state it ended in, with no action and no reward. A state
/// or an action that is a std::vector has a column for each of its components, `state_0`,
/// `state_1` and so on.
///
template <typename StateType, typename ActionType> class Demonstrations
{
  public:
    typedef StateType state_type;
    typedef ActionType action_type;
    typedef Trajectory<StateType, ActionType> trajectory_type;
    typedef typename std::vector<trajectory_type>::const_iterator const_iterator;

    Demonstrations() = default;

    ///
    /// \brief Add an episode. Throws std::invalid_argument if it does not have one state more
    /// than actions, and a reward for every action.
    ///
    void add(trajectory_type trajectory)
    {
        if (trajectory.states.size() != trajectory.actions.size() + 1 ||
            trajectory.rewards.size() != trajectory.actions.size())
        {
            throw std::invalid_argument("demonstrations: an episode needs one state more than "
                                        "actions, and a reward for every action");
        }
        trajectories_.push_back(std::move(trajectory));
    }

    ///
    /// \brief The number of episodes
    ///
    uint_t size() const noexcept { return trajectories_.size(); }
    bool empty() const noexcept { return trajectories_.empty(); }

    const trajectory_type &operator[](uint_t i) const { return trajectories_.at(i); }
    const_iterator begin() const noexcept { return trajectories_.begin(); }
    const_iterator end() const noexcept { return trajectories_.end(); }

    ///
    /// \brief The steps of all the episodes
    ///
    uint_t n_steps() const noexcept
    {
        uint_t n = 0;
        for (const auto &t : trajectories_)
        {
            n += t.n_steps();
        }
        return n;
    }

    ///
    /// \brief The total reward of an episode, on average over the episodes
    ///
    real_t mean_total_reward() const noexcept
    {
        if (trajectories_.empty())
        {
            return 0.0;
        }
        real_t total = 0.0;
        for (const auto &t : trajectories_)
        {
            total += t.total_reward();
        }
        return total / static_cast<real_t>(trajectories_.size());
    }

    ///
    /// \brief Write the episodes to a CSV file. Throws std::runtime_error if the file cannot be
    /// written, and std::invalid_argument if the states, or the actions, do not all have the same
    /// number of components.
    ///
    void save_csv(const std::string &path)
        const requires detail::csv_value<StateType> && detail::csv_value<ActionType>;

    ///
    /// \brief Read episodes from a CSV file written by save_csv(). Throws std::runtime_error if the
    /// file cannot be read or is not in that form.
    ///
    static Demonstrations load_csv(const std::string &path) requires detail::csv_value<StateType> &&
        detail::csv_value<ActionType>;

  private:
    std::vector<trajectory_type> trajectories_;
};

template <typename StateType, typename ActionType>
void Demonstrations<StateType, ActionType>::save_csv(const std::string &path)
    const requires detail::csv_value<StateType> && detail::csv_value<ActionType>
{
    constexpr bool state_vector = !std::is_arithmetic_v<StateType>;
    constexpr bool action_vector = !std::is_arithmetic_v<ActionType>;

    // every state, and every action, must have as many components as the first
    std::size_t n_state = state_vector ? 0 : 1;
    std::size_t n_action = action_vector ? 0 : 1;
    bool seen_state = false;
    bool seen_action = false;
    for (const auto &t : trajectories_)
    {
        for (const auto &s : t.states)
        {
            const auto n = detail::n_columns(s);
            if (seen_state && n != n_state)
            {
                throw std::invalid_argument("demonstrations: the states differ in size");
            }
            n_state = n;
            seen_state = true;
        }
        for (const auto &a : t.actions)
        {
            const auto n = detail::n_columns(a);
            if (seen_action && n != n_action)
            {
                throw std::invalid_argument("demonstrations: the actions differ in size");
            }
            n_action = n;
            seen_action = true;
        }
    }

    std::ofstream out(path);
    if (!out)
    {
        throw std::runtime_error("demonstrations: cannot write " + path);
    }
    out << "episode,step,";
    detail::column_names(out, "state", n_state, state_vector);
    out << ',';
    detail::column_names(out, "action", n_action, action_vector);
    out << ",reward\n";

    for (std::size_t e = 0; e < trajectories_.size(); ++e)
    {
        const auto &t = trajectories_[e];
        for (std::size_t i = 0; i < t.states.size(); ++i)
        {
            out << e << ',' << i << ',';
            detail::write_value(out, t.states[i]);
            out << ',';
            if (i < t.actions.size())
            {
                detail::write_value(out, t.actions[i]);
                out << ',';
                detail::write_number(out, t.rewards[i]);
            }
            else
            {
                // the last state of an episode: no action, no reward
                out << std::string(n_action, ',');
            }
            out << '\n';
        }
    }
    if (!out)
    {
        throw std::runtime_error("demonstrations: cannot write " + path);
    }
}

template <typename StateType, typename ActionType>
Demonstrations<StateType, ActionType> Demonstrations<StateType, ActionType>::load_csv(
    const std::string &path) requires detail::csv_value<StateType> && detail::csv_value<ActionType>
{
    std::ifstream in(path);
    if (!in)
    {
        throw std::runtime_error("demonstrations: cannot read " + path);
    }
    std::string line;
    if (!std::getline(in, line))
    {
        throw std::runtime_error("demonstrations: " + path + " is empty");
    }

    // the header gives the number of components of a state and of an action
    const auto header = detail::split_csv_line(line);
    std::size_t n_state = 0;
    std::size_t n_action = 0;
    for (const auto &name : header)
    {
        if (name.rfind("state", 0) == 0)
        {
            ++n_state;
        }
        else if (name.rfind("action", 0) == 0)
        {
            ++n_action;
        }
    }
    if (header.size() < 3 || header[0] != "episode" || header[1] != "step" ||
        header.back() != "reward" || n_state == 0 || n_action == 0 ||
        header.size() != 3 + n_state + n_action ||
        (std::is_arithmetic_v<StateType> && n_state != 1) ||
        (std::is_arithmetic_v<ActionType> && n_action != 1))
    {
        throw std::runtime_error("demonstrations: " + path +
                                 " does not have the columns of these demonstrations");
    }

    Demonstrations demonstrations;
    trajectory_type current;
    long long episode = -1;
    bool open = false;
    uint_t line_number = 1;
    while (std::getline(in, line))
    {
        ++line_number;
        if (line.empty())
        {
            continue;
        }
        const auto fields = detail::split_csv_line(line);
        if (fields.size() != header.size())
        {
            throw std::runtime_error("demonstrations: line " + std::to_string(line_number) +
                                     " of " + path + " has the wrong number of fields");
        }
        const auto e = detail::read_number<long long>(fields[0]);
        const auto step = detail::read_number<long long>(fields[1]);
        if (e != episode)
        {
            if (open)
            {
                throw std::runtime_error("demonstrations: episode " + std::to_string(episode) +
                                         " of " + path + " has no last state");
            }
            episode = e;
            current = trajectory_type();
        }
        if (step != static_cast<long long>(current.states.size()))
        {
            throw std::runtime_error("demonstrations: line " + std::to_string(line_number) +
                                     " of " + path + " is out of order");
        }
        current.states.push_back(detail::read_value<StateType>(fields, 2, n_state));
        if (fields[2 + n_state].empty())
        {
            // the last state of the episode
            demonstrations.add(std::move(current));
            current = trajectory_type();
            open = false;
        }
        else
        {
            current.actions.push_back(
                detail::read_value<ActionType>(fields, 2 + n_state, n_action));
            current.rewards.push_back(detail::read_number<real_t>(fields.back()));
            open = true;
        }
    }
    if (open)
    {
        throw std::runtime_error("demonstrations: the last episode of " + path +
                                 " has no last state");
    }
    return demonstrations;
}

///
/// \brief Record `n_episodes` episodes of `policy` in `env`, episode `i` started with
/// `env.reset(first_seed + i)`.
///
/// `policy` is called with the state and returns the action, `policy(state)`; a stochastic expert
/// keeps a random generator of its own. The environment must have been made.
///
template <typename Env, typename Policy>
requires requires(Env &env, uint_t seed) { env.reset(seed); }
auto record_demonstrations(Env &env, Policy &&policy, uint_t n_episodes, uint_t first_seed = 0)
    -> Demonstrations<typename Env::state_type, typename Env::action_type>
{
    typedef Demonstrations<typename Env::state_type, typename Env::action_type> result_type;
    result_type demonstrations;
    for (uint_t i = 0; i < n_episodes; ++i)
    {
        typename result_type::trajectory_type trajectory;
        auto time_step = env.reset(first_seed + i);
        trajectory.states.push_back(time_step.observation());
        while (!time_step.last())
        {
            const typename Env::action_type action = policy(trajectory.states.back());
            time_step = env.step(action);
            trajectory.actions.push_back(action);
            trajectory.rewards.push_back(time_step.reward());
            trajectory.states.push_back(time_step.observation());
        }
        demonstrations.add(std::move(trajectory));
    }
    return demonstrations;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_DEMONSTRATIONS_H
