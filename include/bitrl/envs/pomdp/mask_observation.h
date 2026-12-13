#ifndef BITRL_ENVS_POMDP_MASK_OBSERVATION_H
#define BITRL_ENVS_POMDP_MASK_OBSERVATION_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"

#include <optional>
#include <utility>
#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief Let the agent see only some components of the observation.
///
/// `MaskObservation<CartPole> env(CartPole(), {0, 2})` keeps the position of the cart and the
/// angle of the pole, components 0 and 2, and hides the two velocities. The components are kept
/// in the order given, and a component can be given more than once. An index past the end of the
/// wrapped observation throws std::out_of_range when it is observed.
///
template <typename Env>
requires vector_observation_concept<typename Env::state_type>
class MaskObservation final
    : public ObservationWrapper<MaskObservation<Env>, Env, typename Env::state_type>
{
  public:
    typedef ObservationWrapper<MaskObservation<Env>, Env, typename Env::state_type> base_type;
    typedef typename base_type::observation_type observation_type;
    typedef typename base_type::inner_observation_type inner_observation_type;

    MaskObservation(Env env, std::vector<uint_t> kept)
        : base_type(std::move(env)), kept_(std::move(kept))
    {
    }

    ///
    /// \brief The components of the wrapped observation the agent sees, in order
    ///
    const std::vector<uint_t> &kept() const noexcept { return kept_; }

  private:
    friend base_type;

    observation_type begin_episode_(const inner_observation_type &inner, std::optional<uint_t>)
    {
        return observe_(inner);
    }

    observation_type observe_(const inner_observation_type &inner) const
    {
        observation_type out;
        out.reserve(kept_.size());
        for (const auto k : kept_)
        {
            out.push_back(inner.at(k));
        }
        return out;
    }

    std::vector<uint_t> kept_;
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_MASK_OBSERVATION_H
