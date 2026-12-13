#ifndef BITRL_ENVS_POMDP_POMDP_CONCEPTS_H
#define BITRL_ENVS_POMDP_POMDP_CONCEPTS_H

#include <concepts>
#include <cstddef>
#include <type_traits>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief An environment the agent sees only in part: a partially observable Markov decision
/// process.
///
/// In bitrl the agent is given `state_type`, the observation of a TimeStep, and the solvers
/// learn from it. In a fully observed environment that is the state. In a partially observable
/// one it is the observation, `observation_type`, the same type, and the state it comes from
/// is hidden: `hidden_state()` returns it. An agent should not act on the hidden state. It is
/// there to check an agent, to draw what happened, and for a critic that learns in simulation
/// what the agent cannot see.
///
template <typename Env>
concept partially_observable_env_concept = requires(const Env &env)
{
    typename Env::observation_type;
    typename Env::hidden_state_type;
    {
        env.hidden_state()
        } -> std::convertible_to<typename Env::hidden_state_type>;
}
&&std::same_as<typename Env::state_type, typename Env::observation_type>;

///
/// \brief An observation that is a vector of numbers, such as `std::vector<real_t>`
///
template <typename T>
concept vector_observation_concept = std::is_arithmetic_v<typename T::value_type> &&
    requires(T v, const T &c, std::size_t i)
{
    {
        c.size()
        } -> std::convertible_to<std::size_t>;
    c.at(i);
    v.reserve(i);
    v.push_back(c[i]);
};

///
/// \brief A vector observation of floating point numbers
///
template <typename T>
concept real_vector_observation_concept =
    vector_observation_concept<T> && std::floating_point<typename T::value_type>;

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_POMDP_CONCEPTS_H
