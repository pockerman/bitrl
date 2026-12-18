#ifndef BITRL_UTILS_TORCH_DEVICE_H
#define BITRL_UTILS_TORCH_DEVICE_H

#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include <torch/torch.h>

#include <vector>

namespace bitrl
{
namespace utils
{
namespace pytorch
{

///
/// \brief The first GPU when libtorch can see one, the CPU otherwise
///
/// The library never picks the GPU on its own: algorithms run on the device in their
/// configuration, the CPU by default. Applications that want the GPU when there is one pass this.
///
inline torch::Device default_device()
{
    return torch::cuda::is_available() ? torch::Device(torch::kCUDA, 0)
                                       : torch::Device(torch::kCPU);
}

///
/// \brief The device a network's parameters are on; the CPU for a network without any
///
/// A network that turns an observation into a tensor in its own act() or evaluate() uses it to put
/// the tensor where its parameters are, since an algorithm may have moved it:
/// `torch::tensor(state).to(device_of(*this))`.
///
inline torch::Device device_of(const torch::nn::Module &module)
{
    const auto parameters = module.parameters();
    return parameters.empty() ? torch::Device(torch::kCPU) : parameters.front().device();
}

///
/// \brief The CPU, then every GPU libtorch can see
///
inline std::vector<torch::Device> available_devices()
{
    std::vector<torch::Device> devices{torch::Device(torch::kCPU)};
    const auto n_gpus = static_cast<int>(torch::cuda::device_count());
    for (int i = 0; i < n_gpus; ++i)
    {
        devices.emplace_back(torch::kCUDA, static_cast<torch::DeviceIndex>(i));
    }
    return devices;
}

} // namespace pytorch
} // namespace utils
} // namespace bitrl

#endif
#endif // BITRL_UTILS_TORCH_DEVICE_H
