#ifndef BITRL_ENVS_POMDP_ONE_HOT_OBSERVATION_H
#define BITRL_ENVS_POMDP_ONE_HOT_OBSERVATION_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"

#include <concepts>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief Turn an observation that is one of n, an integer less than n, into a vector of n
/// numbers, 1 at the observation and 0 elsewhere, for an agent that takes vectors, such as a
/// neural network.
///
/// `n` is the number of observations of the wrapped environment, `n_observations()`. An
/// observation of n or more throws std::out_of_range. Wrap the result in ObservationHistory to
/// give the agent the last few observations:
/// `ObservationHistory<OneHotObservation<TMaze>>`.
///
template <typename Env>
requires std::unsigned_integral<typename Env::state_type> && requires(const Env &e)
{
    {
        e.n_observations()
        } -> std::convertible_to<uint_t>;
}
class OneHotObservation final
    : public ObservationWrapper<OneHotObservation<Env>, Env, std::vector<real_t>>
{
  public:
    typedef ObservationWrapper<OneHotObservation<Env>, Env, std::vector<real_t>> base_type;
    typedef typename base_type::observation_type observation_type;
    typedef typename base_type::inner_observation_type inner_observation_type;

    explicit OneHotObservation(Env env) : base_type(std::move(env)) {}

    ///
    /// \brief The length of the observation: the number of observations of the wrapped
    /// environment
    ///
    uint_t n_inputs() const { return this->env().n_observations(); }

  private:
    friend base_type;

    observation_type begin_episode_(const inner_observation_type &inner, std::optional<uint_t>)
    {
        return observe_(inner);
    }

    observation_type observe_(const inner_observation_type &inner) const
    {
        const uint_t n = n_inputs();
        if (inner >= n)
        {
            throw std::out_of_range("OneHotObservation: observation " + std::to_string(inner) +
                                    " is not less than " + std::to_string(n));
        }
        observation_type out(n, 0.0);
        out[inner] = 1.0;
        return out;
    }
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_ONE_HOT_OBSERVATION_H
