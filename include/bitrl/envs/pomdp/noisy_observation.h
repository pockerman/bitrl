#ifndef BITRL_ENVS_POMDP_NOISY_OBSERVATION_H
#define BITRL_ENVS_POMDP_NOISY_OBSERVATION_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/observation_wrapper.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/maths/statistics/portable_normal.h"

#include <cstdint>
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
/// \brief Add normal noise to every component of the observation, as a sensor does.
///
/// `NoisyObservation<CartPole> env(CartPole(), {0.05, 0.0, 0.01, 0.0})` measures the position of
/// the cart with a standard deviation of 5 cm, the angle of the pole with one of 0.01 rad, and
/// the velocities without noise. A single standard deviation is used for every component.
///
/// The noise is the same on every machine. Each episode that starts with reset(seed) draws its
/// noise from `seed` and the seed of the wrapper, so the same seed gives the same noisy
/// observations; reset() goes on drawing from where the last episode stopped.
///
template <typename Env>
requires real_vector_observation_concept<typename Env::state_type>
class NoisyObservation final
    : public ObservationWrapper<NoisyObservation<Env>, Env, typename Env::state_type>
{
  public:
    typedef ObservationWrapper<NoisyObservation<Env>, Env, typename Env::state_type> base_type;
    typedef typename base_type::observation_type observation_type;
    typedef typename base_type::inner_observation_type inner_observation_type;

    ///
    /// \brief Noise with a standard deviation for each component, or one for all of them
    ///
    NoisyObservation(Env env, std::vector<real_t> stddev, std::uint64_t seed = 42)
        : base_type(std::move(env)), stddev_(std::move(stddev)), seed_(seed), normal_(seed)
    {
        if (stddev_.empty())
        {
            throw std::invalid_argument("NoisyObservation: give at least one standard deviation");
        }
        for (const auto s : stddev_)
        {
            if (s < 0.0)
            {
                throw std::invalid_argument(
                    "NoisyObservation: a standard deviation cannot be negative");
            }
        }
    }

    ///
    /// \brief The same standard deviation for every component
    ///
    NoisyObservation(Env env, real_t stddev, std::uint64_t seed = 42)
        : NoisyObservation(std::move(env), std::vector<real_t>{stddev}, seed)
    {
    }

    const std::vector<real_t> &stddev() const noexcept { return stddev_; }

  private:
    friend base_type;

    observation_type begin_episode_(const inner_observation_type &inner,
                                    std::optional<uint_t> seed)
    {
        if (seed)
        {
            // mix the two seeds, so that nearby episode seeds do not share their noise
            normal_ = maths::stats::PortableNormal(seed_ ^ (0x9E3779B97F4A7C15ULL * (*seed + 1)));
        }
        return observe_(inner);
    }

    observation_type observe_(const inner_observation_type &inner)
    {
        if (stddev_.size() != 1 && stddev_.size() != inner.size())
        {
            throw std::invalid_argument("NoisyObservation: " + std::to_string(stddev_.size()) +
                                        " standard deviations for an observation of " +
                                        std::to_string(inner.size()) + " components");
        }
        observation_type out = inner;
        for (std::size_t i = 0; i < out.size(); ++i)
        {
            const real_t s = stddev_.size() == 1 ? stddev_[0] : stddev_[i];
            out[i] += static_cast<typename observation_type::value_type>(s * normal_());
        }
        return out;
    }

    std::vector<real_t> stddev_;
    std::uint64_t seed_;
    maths::stats::PortableNormal normal_;
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_NOISY_OBSERVATION_H
