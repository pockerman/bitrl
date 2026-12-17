#include "bitrl/base/bitrl_config.h"

#ifdef USE_PYTORCH

#include "bitrl/utils/torch_adaptor.h"
#include <cstdint>
#include <torch/torch.h>
#include <vector>

namespace bitrl
{
namespace utils
{
namespace pytorch
{

namespace
{

// torch::from_blob wraps host memory, so the tensor is made on the CPU, copied (the vector may go
// away first) and moved to the device in one step. requires_grad is set last so that the result
// is a leaf
template <typename T>
torch::Tensor from_host(const std::vector<T> &data, torch::ScalarType type, torch::Device device,
                        bool requires_grad)
{
    const auto cpu = torch::from_blob(const_cast<T *>(data.data()),
                                      {static_cast<int64_t>(data.size())}, torch::dtype(type));
    return cpu.to(device, /*non_blocking=*/false, /*copy=*/true).requires_grad_(requires_grad);
}

template <typename T>
torch::Tensor stack_rows(const std::vector<std::vector<T>> &values, torch::Device device,
                         bool requires_grad)
{
    std::vector<torch::Tensor> rows;
    rows.reserve(values.size());
    for (const auto &v : values)
    {
        rows.push_back(TorchAdaptor::to_torch(v, torch::kCPU));
    }
    return torch::stack(rows, 0).to(device).set_requires_grad(requires_grad);
}

} // namespace

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<bool> &data, torch::Device device,
                                                bool /*requires_grad*/)
{
    // std::vector<bool> has no data(); bool tensors cannot require gradients
    std::vector<std::uint8_t> bytes(data.begin(), data.end());
    return from_host(bytes, torch::kUInt8, device, false).to(torch::kBool);
}

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<real_t> &data,
                                                torch::Device device, bool requires_grad)
{
    return from_host(data, torch::kFloat64, device, requires_grad);
}

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<float_t> &data,
                                                torch::Device device, bool requires_grad)
{
    return from_host(data, torch::kFloat, device, requires_grad);
}

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<int_t> &data,
                                                torch::Device device, bool requires_grad)
{
    return from_host(data, torch::kInt, device, requires_grad);
}

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<uint_t> &data,
                                                torch::Device device, bool requires_grad)
{
    const std::vector<lint_t> values(data.begin(), data.end());
    return TorchAdaptor::to_torch(values, device, requires_grad);
}

TorchAdaptor::value_type TorchAdaptor::to_torch(const std::vector<lint_t> &data,
                                                torch::Device device, bool requires_grad)
{
    return from_host(data, torch::kLong, device, requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<TorchAdaptor::value_type> &values,
                                             torch::Device device, bool requires_grad)
{
    return torch::stack(values, 0).to(device).set_requires_grad(requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<std::vector<real_t>> &values,
                                             torch::Device device, bool requires_grad)
{
    return stack_rows(values, device, requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<std::vector<float_t>> &values,
                                             torch::Device device, bool requires_grad)
{
    return stack_rows(values, device, requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<std::vector<lint_t>> &values,
                                             torch::Device device, bool requires_grad)
{
    return stack_rows(values, device, requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<std::vector<int_t>> &values,
                                             torch::Device device, bool requires_grad)
{
    return stack_rows(values, device, requires_grad);
}

template <>
TorchAdaptor::value_type TorchAdaptor::stack(const std::vector<std::vector<bool>> &values,
                                             torch::Device device, bool requires_grad)
{
    return stack_rows(values, device, requires_grad);
}

TorchAdaptor::value_type TorchAdaptor::cat(const std::vector<real_t> &values, torch::Device device,
                                           bool requires_grad)
{
    return TorchAdaptor::to_torch(values, device, requires_grad);
}

torch_tensor_t TorchAdaptor::operator()(real_t value) const
{
    return operator()(std::vector<real_t>(1, value));
}

torch_tensor_t TorchAdaptor::operator()(const std::vector<real_t> &data) const
{
    return torch::tensor(data);
}

torch_tensor_t TorchAdaptor::operator()(const std::vector<float_t> &data) const
{
    return torch::tensor(data);
}

torch_tensor_t TorchAdaptor::operator()(const std::vector<int> &data) const
{
    return torch::tensor(data);
};

template <> std::vector<int> TorchAdaptor::to_vector(torch_tensor_t tensor)
{

    auto cont_t = tensor.cpu().contiguous();
    return std::vector<int>(cont_t.data_ptr<int>(), cont_t.data_ptr<int>() + cont_t.numel());
}

template <> std::vector<uint_t> TorchAdaptor::to_vector(torch_tensor_t tensor)
{

    auto cont_t = tensor.cpu().contiguous();
    return std::vector<uint_t>(cont_t.data_ptr<long int>(),
                               cont_t.data_ptr<long int>() + cont_t.numel());
}

template <> std::vector<lint_t> TorchAdaptor::to_vector(torch_tensor_t tensor)
{

    auto cont_t = tensor.cpu().contiguous();
    return std::vector<lint_t>(cont_t.data_ptr<long int>(),
                               cont_t.data_ptr<long int>() + cont_t.numel());
}

template <> std::vector<float_t> TorchAdaptor::to_vector(torch_tensor_t tensor)
{

    auto cont_t = tensor.cpu().contiguous();
    return std::vector<float>(cont_t.data_ptr<float>(), cont_t.data_ptr<float>() + cont_t.numel());
}

template <> std::vector<real_t> TorchAdaptor::to_vector(torch_tensor_t tensor)
{

    auto cont_t = tensor.cpu().contiguous();
    return std::vector<real_t>(cont_t.data_ptr<double>(),
                               cont_t.data_ptr<double>() + cont_t.numel());
}

} // namespace pytorch
} // namespace utils
} // namespace bitrl
#endif
