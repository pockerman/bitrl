#ifndef BITRL_MATHS_STATISTICS_PORTABLE_NORMAL_H
#define BITRL_MATHS_STATISTICS_PORTABLE_NORMAL_H

#include "bitrl/base/bitrl_types.h"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>

namespace bitrl
{
namespace maths::stats
{

///
/// \brief Normal random numbers that are the same on every machine.
///
/// std::normal_distribution is left to the standard library, so two machines can draw other
/// numbers from the same seed. This draws them from std::mt19937_64, whose numbers the standard
/// fixes, with the Box-Muller transform, so that ranks on any machines make the same noise,
/// and an experiment gives the same numbers wherever it runs.
///
class PortableNormal
{
  public:
    explicit PortableNormal(std::uint64_t seed) : rng_(seed) {}

    real_t operator()()
    {
        if (has_spare_)
        {
            has_spare_ = false;
            return spare_;
        }
        // u1 in (0, 1], u2 in [0, 1), from the top 53 bits
        const real_t u1 = (static_cast<real_t>(rng_() >> 11) + 1.0) * 0x1.0p-53;
        const real_t u2 = static_cast<real_t>(rng_() >> 11) * 0x1.0p-53;
        const real_t r = std::sqrt(-2.0 * std::log(u1));
        const real_t a = 2.0 * std::numbers::pi_v<real_t> * u2;
        spare_ = r * std::sin(a);
        has_spare_ = true;
        return r * std::cos(a);
    }

  private:
    std::mt19937_64 rng_;
    real_t spare_{0.0};
    bool has_spare_{false};
};

} // namespace maths::stats
} // namespace bitrl

#endif // BITRL_MATHS_STATISTICS_PORTABLE_NORMAL_H
