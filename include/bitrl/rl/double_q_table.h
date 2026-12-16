#ifndef BITRL_RL_DOUBLE_Q_TABLE_H
#define BITRL_RL_DOUBLE_Q_TABLE_H

///
/// \file double_q_table.h
/// \brief The two tables of double Q-learning, and the greedy action of their sum
///

#include "bitrl/base/bitrl_config.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/maths/vector_math.h"

#ifdef BITRL_DEBUG
#include <cassert>
#endif

#include <map>
#include <tuple>
#include <vector>

namespace bitrl::rl
{

namespace detail
{

template <typename StateTp>
DynVec<real_t> get_table_values_(const DynMat<real_t> &table, const StateTp &state)
{
    return table.row(state);
}

template <typename StateTp>
const DynVec<real_t> &get_table_values_(const std::map<StateTp, DynVec<real_t>> &table,
                                        const StateTp &state)
{

    auto itr = table.find(state);
#ifdef BITRL_DEBUG
    if (itr == table.end())
    {
        assert(false && "Invalid state given");
    }
#endif

    return itr->second;
}

template <typename StateTp>
DynVec<real_t> &get_table_values_(std::map<StateTp, DynVec<real_t>> &table, const StateTp &state)
{

    auto itr = table.find(state);
#ifdef BITRL_DEBUG
    if (itr == table.end())
    {
        assert(false && "Invalid state given");
    }
#endif

    return itr->second;
}

} // namespace detail

template <typename TableTp> struct with_double_q_table_mixin;

///
/// \brief The WithDoubleQTableMixin struct
///
template <> struct with_double_q_table_mixin<DynMat<real_t>>
{
    typedef uint_t index_type;
    typedef uint_t state_type;
    typedef uint_t action_type;
    typedef real_t value_type;

    ///
    /// \brief q_table_1
    ///
    DynMat<value_type> q_table_1;

    ///
    /// \brief q_table_2
    ///
    DynMat<value_type> q_table_2;

    ///
    /// \brief initialize
    /// \param n_states
    /// \param n_actions
    /// \param init_value
    ///
    void initialize(const std::vector<index_type> &indices, action_type n_actions,
                    real_t init_value);

    ///
    /// \brief initialize. Sizes both tables to n_states x n_actions and sets
    /// every entry to init_value
    ///
    void initialize(state_type n_states, action_type n_actions, real_t init_value)
    {
        q_table_1 = DynMat<value_type>::Constant(n_states, n_actions, init_value);
        q_table_2 = DynMat<value_type>::Constant(n_states, n_actions, init_value);
    }

    ///
    ///
    ///
    template <int index> value_type get(const state_type &state, const action_type action) const;

    template <int index>
    void set(const state_type &state, const action_type action, const value_type value);
};

template <>
inline with_double_q_table_mixin<DynMat<real_t>>::value_type
with_double_q_table_mixin<DynMat<real_t>>::get<1>(const state_type &state,
                                                  const action_type action) const
{
    return q_table_1(state, action);
}

template <>
inline with_double_q_table_mixin<DynMat<real_t>>::value_type
with_double_q_table_mixin<DynMat<real_t>>::get<2>(const state_type &state,
                                                  const action_type action) const
{
    return q_table_2(state, action);
}

template <>
inline void with_double_q_table_mixin<DynMat<real_t>>::set<1>(const state_type &state,
                                                              const action_type action,
                                                              const value_type value)
{
    q_table_1(state, action) = value;
}

template <>
inline void with_double_q_table_mixin<DynMat<real_t>>::set<2>(const state_type &state,
                                                              const action_type action,
                                                              const value_type value)
{
    q_table_2(state, action) = value;
}

template <typename KeyTp> struct with_double_q_table_mixin<std::map<KeyTp, DynVec<real_t>>>
{

    typedef KeyTp index_type;
    typedef KeyTp state_type;
    typedef uint_t action_type;
    typedef real_t value_type;

    ///
    /// \brief q_table_1
    ///
    std::map<KeyTp, DynVec<real_t>> q_table_1;

    ///
    /// \brief q_table_2
    ///
    std::map<KeyTp, DynVec<real_t>> q_table_2;

    ///
    /// \brief initialize
    /// \param n_states
    /// \param n_actions
    /// \param init_value
    ///
    void initialize(const std::vector<index_type> &indices, action_type n_actions,
                    real_t init_value);

    ///
    ///
    ///
    template <int index> value_type get(const state_type &state, const action_type action) const;

    ///
    ///
    ///
    template <int index>
    void set(const state_type &state, const action_type action, const value_type value);
};

template <typename KeyTp>
void with_double_q_table_mixin<std::map<KeyTp, DynVec<real_t>>>::initialize(
    const std::vector<index_type> &indices, action_type n_actions, real_t init_value)
{

    DynVec<real_t> init_vals(n_actions, init_value);

    for (uint_t i = 0; i < indices.size(); ++i)
    {

        q_table_1[indices[i]] = init_vals;
        q_table_2[indices[i]] = init_vals;
    }
}

template <typename KeyTp>
template <int index>
typename with_double_q_table_mixin<std::map<KeyTp, DynVec<real_t>>>::value_type
with_double_q_table_mixin<std::map<KeyTp, DynVec<real_t>>>::get(const state_type &state,
                                                                const action_type action) const
{

    static_assert(index == 1 || index == 2, "Invalid index for template parameter");
    if (index == 1)
    {
        return detail::get_table_values_(q_table_1, state)[action];
    }

    return detail::get_table_values_(q_table_2, state)[action];
}

template <typename KeyTp>
template <int index>
void with_double_q_table_mixin<std::map<KeyTp, DynVec<real_t>>>::set(const state_type &state,
                                                                     const action_type action,
                                                                     const value_type value)
{

    static_assert(index == 1 || index == 2, "Invalid index for template parameter");

    if (index == 1)
    {
        auto &vals1 = detail::get_table_values_(q_table_1, state);
        vals1[action] = value;
    }

    auto &vals2 = detail::get_table_values_(q_table_2, state);
    vals2[action] = value;
}

struct with_double_q_table_max_action_mixin
{

    ///
    /// \brief Returns the max action by averaging the state values from the two tables
    ///
    template <typename TableTp, typename StateTp>
    static uint_t max_action(const TableTp &q1_table, const TableTp &q2_table, const StateTp &state,
                             uint_t n_actions);

    ///
    /// \brief Returns the max action by averaging the state values from the two tables
    ///
    template <typename TableTp, typename StateTp>
    static uint_t max_action(const TableTp &q1_table, const StateTp &state, uint_t n_actions);
};

template <typename TableTp, typename StateTp>
uint_t with_double_q_table_max_action_mixin::max_action(const TableTp &q1_table,
                                                        const TableTp &q2_table,
                                                        const StateTp &state, uint_t /*n_actions*/)
{

    const DynVec<real_t> sum =
        detail::get_table_values_(q1_table, state) + detail::get_table_values_(q2_table, state);
    Eigen::Index idx = 0;
    sum.maxCoeff(&idx);
    return static_cast<uint_t>(idx);
}

template <typename TableTp, typename StateTp>
uint_t with_double_q_table_max_action_mixin::max_action(const TableTp &q_table,
                                                        const StateTp &state, uint_t /*n_actions*/)
{

    const DynVec<real_t> vals = detail::get_table_values_(q_table, state);
    Eigen::Index idx = 0;
    vals.maxCoeff(&idx);
    return static_cast<uint_t>(idx);
}

} // namespace bitrl::rl

#endif // BITRL_RL_DOUBLE_Q_TABLE_H
