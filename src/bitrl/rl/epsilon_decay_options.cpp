#include "bitrl/rl/epsilon_decay_options.h"

#include <cmath>
#include <stdexcept>

namespace bitrl::rl
{

real_t with_decay_epsilon_option_mixin::decay_eps(uint_t episode_index)
{

    switch (decay_op)
    {

    case EpsilonDecayOptionType::NONE:
    {
        break;
    }
    case EpsilonDecayOptionType::INVERSE_STEP:
    {
        if (episode_index == 0)
        {
            episode_index = 1;
        }

        // there are various methods to do epsilon
        // reduction
        eps = 1.0 / episode_index;

        if (eps < min_eps)
        {
            eps = min_eps;
        }
        break;
    }
    case EpsilonDecayOptionType::EXPONENTIAL:
    {
        eps = min_eps + (max_eps - min_eps) * std::exp(-epsilon_decay * episode_index);
        break;
    }
    case EpsilonDecayOptionType::CONSTANT_RATE:
    {
        eps -= epsilon_decay;

        if (eps < min_eps)
        {
            eps = min_eps;
        }
        break;
    }
    default:
    {
        throw std::logic_error("Invalid decay type");
    }
    }

    return eps;
}

} // namespace bitrl::rl
