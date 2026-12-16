#ifndef SPACE_TYPE_H
#define SPACE_TYPE_H

#include "bitrl/base/bitrl_types.h"
#include <random>
#include <vector>

#include <type_traits>

namespace bitrl
{
namespace envs
{

///
/// \brief A scalar discrete space can be used
/// to denote a space that only has a single value
/// at each time. For example consider the FrozenLake environment
/// then both the state and the action spaces are ScalarDiscreteSpace
///
/// The space holds the integers in [s, e): e - s values, from s to e - 1.
///
template <uint_t s, uint_t e> struct ScalarDiscreteSpace
{

    ///
    /// \brief item_t
    ///
    typedef uint_t space_item_type;

    ///
    /// \brief The limits of the space
    ///
    static constexpr IntegralRange<s, e> limits = IntegralRange<s, e>();

    ///
    /// \brief The overall size of the space meaning
    /// how many elements can potentially the space have
    ///
    static constexpr uint_t size = e - s; // IntegralRange<s, e>::size;

    ///
    /// \brief An element of the space drawn uniformly, from a random seed
    ///
    static space_item_type sample();

    ///
    /// \brief An element of the space drawn uniformly
    /// \param seed The seed of the random engine
    ///
    static space_item_type sample(uint_t seed);

    ///
    /// \brief Elements of the space drawn uniformly
    /// \param seed The seed of the random engine
    /// \param size How many elements to draw
    ///
    static std::vector<space_item_type> sample(uint_t seed, uint_t size);
};

// the space holds s, s + 1, ..., e - 1
template <uint_t s, uint_t e>
typename ScalarDiscreteSpace<s, e>::space_item_type ScalarDiscreteSpace<s, e>::sample()
{
    std::uniform_int_distribution<> dist(IntegralRange<s, e>::S, IntegralRange<s, e>::E - 1);
    std::random_device rd;
    std::mt19937 gen(rd());
    return dist(gen);
}

template <uint_t s, uint_t e>
typename ScalarDiscreteSpace<s, e>::space_item_type ScalarDiscreteSpace<s, e>::sample(uint_t seed)
{
    std::uniform_int_distribution<> dist(IntegralRange<s, e>::S, IntegralRange<s, e>::E - 1);
    std::mt19937 gen(seed);
    return dist(gen);
}

template <uint_t s, uint_t e>
std::vector<typename ScalarDiscreteSpace<s, e>::space_item_type>
ScalarDiscreteSpace<s, e>::sample(uint_t seed, uint_t size)
{
    std::vector<typename ScalarDiscreteSpace<s, e>::space_item_type> vals_;
    vals_.reserve(size);

    std::uniform_int_distribution<> dist(IntegralRange<s, e>::S, IntegralRange<s, e>::E - 1);
    std::mt19937 gen(seed);
    for (uint_t i = 0; i < size; ++i)
    {
        vals_.push_back(dist(gen));
    }

    return vals_;
}

template <uint_t Size> struct ContinuousScalareSpace
{
    ///
    /// \brief item_t
    ///
    typedef real_t space_item_type;

    ///
    /// \brief The overall size of the space meaning
    /// how many elements can potentially the space have
    ///
    static constexpr uint_t size = Size;
};

template <uint_t Size, typename T = real_t> struct ContinuousVectorSpace
{
    static_assert(std::is_floating_point_v<T> == true && "Floating point type is expected");

    ///
    /// \brief The overall size of the space meaning
    /// how many elements can potentially the space have
    ///
    static constexpr uint_t size = Size;

    ///
    /// \brief item_t
    ///
    typedef std::vector<T> space_item_type;
};

template <uint_t SpaceSize, typename T = uint_t> struct DiscreteVectorSpace
{
    static_assert(std::is_integral_v<T> == true && "Integral type is expected");

    ///
    /// \brief item_t
    ///
    typedef std::vector<T> space_item_type;

    ///
    /// \brief size. The number of members in the space
    ///
    static constexpr uint_t size = SpaceSize;
};

} // namespace envs
} // namespace bitrl
#endif