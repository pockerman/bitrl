#ifndef BITRL_ENVS_POMDP_OBSERVATION_HISTORY_H
#define BITRL_ENVS_POMDP_OBSERVATION_HISTORY_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"

#include <deque>
#include <optional>
#include <stdexcept>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief Give the agent the last few observations, one after the other.
///
/// The simplest memory: a policy that sees the last `length` observations can tell how they
/// change, which one observation cannot show. `ObservationHistory<MaskObservation<CartPole>>`
/// with a length of 2 gives \f$[x_{t-1}, \theta_{t-1}, x_t, \theta_t]\f$, from which the
/// velocities the mask hides can be estimated.
///
/// The observations are put one after the other, the oldest first, so the observation has
/// `length` times as many components as the wrapped one. At the start of an episode there is
/// only one observation, and it fills every place.
///
template <typename Env>
requires vector_observation_concept<typename Env::state_type>
class ObservationHistory final
    : public ObservationWrapper<ObservationHistory<Env>, Env, typename Env::state_type>
{
  public:
    typedef ObservationWrapper<ObservationHistory<Env>, Env, typename Env::state_type> base_type;
    typedef typename base_type::observation_type observation_type;
    typedef typename base_type::inner_observation_type inner_observation_type;

    ObservationHistory(Env env, uint_t length) : base_type(std::move(env)), length_(length)
    {
        if (length_ == 0)
        {
            throw std::invalid_argument("ObservationHistory: the length must be at least 1");
        }
    }

    ///
    /// \brief How many observations the agent sees
    ///
    uint_t length() const noexcept { return length_; }

  private:
    friend base_type;

    observation_type begin_episode_(const inner_observation_type &inner, std::optional<uint_t>)
    {
        history_.assign(length_, inner);
        return joined_();
    }

    observation_type observe_(const inner_observation_type &inner)
    {
        history_.pop_front();
        history_.push_back(inner);
        return joined_();
    }

    observation_type joined_() const
    {
        observation_type out;
        out.reserve(history_.size() * history_.front().size());
        for (const auto &o : history_)
        {
            for (std::size_t i = 0; i < o.size(); ++i)
            {
                out.push_back(o[i]);
            }
        }
        return out;
    }

    uint_t length_;
    std::deque<inner_observation_type> history_;
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_OBSERVATION_HISTORY_H
