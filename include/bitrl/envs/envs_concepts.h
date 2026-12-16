#ifndef BITRL_ENVS_ENVS_CONCEPTS_H
#define BITRL_ENVS_ENVS_CONCEPTS_H

#include <type_traits>

namespace bitrl
{
namespace envs
{

///
/// \brief An environment whose states and actions are both integers, as tabular algorithms need
///
template <typename EnvTp>
concept discrete_world_concept = std::is_integral<typename EnvTp::action_type>::value &&
    std::is_integral<typename EnvTp::state_type>::value;

} // namespace envs
} // namespace bitrl

#endif // BITRL_ENVS_ENVS_CONCEPTS_H
