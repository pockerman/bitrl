#ifndef BITRL_RL_EPSILON_DECAY_OPTIONS_H
#define BITRL_RL_EPSILON_DECAY_OPTIONS_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/maths/vector_math.h"

#include <random>
#include <string>

namespace bitrl
{
namespace rl
{

enum class EpsilonDecayOptionType : int
{
    INVALID_TYPE = 0,
    NONE,
    EXPONENTIAL,
    INVERSE_STEP,
    CONSTANT_RATE
};

///
/// \brief to_string.  Returns the RenderModeType to its stringrepresentation
/// \param type The RenderModeType to convert
/// \return std::string

// inline
// std::string to_string(EpsilonDecayOptionType type){return type._to_string();}

///
/// \brief An epsilon that decays with the episodes, as EpsilonDecayOptionType says, and the
/// epsilon-greedy choice of an action it gives
///
struct with_decay_epsilon_option_mixin
{
    real_t eps_init;
    real_t eps;
    real_t min_eps;
    real_t max_eps;
    real_t epsilon_decay;
    uint_t n_actions;
    uint_t seed;
    EpsilonDecayOptionType decay_op;

    ///
    /// \brief The generator of the random numbers. seed_generator() seeds it
    /// with seed; a new generator in every call would give the same number
    ///
    mutable std::mt19937 generator{};

    ///
    /// \brief seed_generator. Seeds the generator with seed
    ///
    void seed_generator() { generator.seed(seed); }

    ///
    /// \brief decay_eps
    /// \param episode_index
    /// \return
    ///
    real_t decay_eps(uint_t episode_index);

    ///
    ///
    ///
    template <typename VectorType> uint_t choose_action_index(const VectorType &values) const;
};

template <typename VectorType>
uint_t with_decay_epsilon_option_mixin::choose_action_index(const VectorType &values) const
{

    // generate a number in [0, 1]
    std::uniform_real_distribution<> real_dist_(0.0, 1.0);

    if (real_dist_(generator) > this->with_decay_epsilon_option_mixin::eps)
    {
        // select greedy action with probability 1 - epsilon
        return maths::arg_max(values);
    }

    std::uniform_int_distribution<uint_t> distrib_(
        0, this->with_decay_epsilon_option_mixin::n_actions - 1);
    return distrib_(generator);
}

} // namespace rl

} // namespace bitrl

#endif // BITRL_RL_EPSILON_DECAY_OPTIONS_H
