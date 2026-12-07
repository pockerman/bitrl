#ifndef CUBEAI_TYPES_H
#define CUBEAI_TYPES_H

#include "bitrl/base/bitrl_config.h"
#include "bitsim/bitsim_types.h"

#ifdef USE_PYTORCH
#include <torch/torch.h>
#endif

#include <cstddef>
#include <string>

namespace bitrl
{

using namespace bitsim;

///
/// \brief int type
///
using bitsim::int_t;

///
/// \brief long int type
///
using bitsim::lint_t;

///
/// \brief The float precision type
///
using bitsim::float_t;

///
/// \brief The double precision type
///
using bitsim::real_t;

///
/// \brief General matrix type
///
using bitsim::DynMat;

///
/// \brief Square matrix type
///
using bitsim::SquareMat;

///
/// General fixed size at compile time matrix
///
using bitsim::Mat;

///
/// \brief General row vector
///
using bitsim::DynVec;

///
/// Float type vector
///
using FloatVec = DynVec<float_t>;

///
/// Real type vector
///
using bitsim::RealVec;

///
/// \brief Null type. Simple placeholder
///
using bitsim::Null;

///
/// \brief A range of integer values in [s, e]
///
template <uint_t s, uint_t e> struct IntegralRange
{
    using value_type = uint_t;
    static constexpr uint_t S = s;
    static constexpr uint_t E = e;
    static constexpr uint_t size = e - s;
};

///
/// \brief A range of double precision floating point values in [s, e]
///
template <real_t s, real_t e> struct RealRange
{
    using value_type = real_t;
    static constexpr real_t S = s;
    static constexpr real_t E = e;
    static constexpr real_t size = e - s;
};

///
/// \brief The device a tensor lives on
///
enum class DeviceType
{
    INVALID_TYPE = 0,
    CPU = 1,
    GPU = 2
};

#ifdef USE_PYTORCH
///
/// \brief placeholder for torch
///
struct torch_t
{
};

///
/// \brief torch_int_t
///
typedef long int torch_int_t;

///
/// \brief torch_tensor_t
///
typedef torch::Tensor torch_tensor_t;

template <typename T> struct torch_tensor_value_type
{
    typedef T value_type;
};
#endif

} // namespace bitrl

#endif
