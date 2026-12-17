#include "bitrl/base/bitrl_config.h"
#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/algorithms/pg/a2c_config.h"
#include "bitrl/rl/algorithms/pg/ppo_config.h"
#include "bitrl/rl/algorithms/pg/reinforce_config.h"
#include "bitrl/utils/torch_adaptor.h"
#include "bitrl/utils/torch_device.h"

#include <gtest/gtest.h>
#include <torch/torch.h>

#include <vector>

namespace
{
using bitrl::lint_t;
using bitrl::real_t;
using bitrl::uint_t;
using bitrl::utils::pytorch::available_devices;
using bitrl::utils::pytorch::default_device;
using bitrl::utils::pytorch::TorchAdaptor;
} // namespace

TEST(TestTorchDevice, AvailableDevicesStartWithTheCpuThenEveryGpu)
{
    const auto devices = available_devices();
    ASSERT_FALSE(devices.empty());
    EXPECT_TRUE(devices.front().is_cpu());
    EXPECT_EQ(devices.size(), 1 + torch::cuda::device_count());
}

TEST(TestTorchDevice, DefaultDeviceIsTheFirstGpuWhenThereIsOne)
{
    const auto device = default_device();
    if (torch::cuda::is_available())
    {
        EXPECT_EQ(device, torch::Device(torch::kCUDA, 0));
    }
    else
    {
        EXPECT_TRUE(device.is_cpu());
    }
}

// Configured with USE_CUDA=ON, the tests expect a GPU: a missing one is a failure, not a skip
TEST(TestTorchDevice, ConfiguredForCudaFindsAGpu)
{
#ifdef USE_CUDA
    EXPECT_TRUE(torch::cuda::is_available()) << "bitrl was configured with USE_CUDA=ON";
#else
    GTEST_SKIP() << "bitrl was configured without USE_CUDA";
#endif
}

TEST(TestTorchDevice, PolicyGradientConfigsDefaultToTheCpu)
{
    EXPECT_TRUE(bitrl::rl::algos::pg::A2CConfig{}.device.is_cpu());
    EXPECT_TRUE(bitrl::rl::algos::pg::PPOConfig{}.device.is_cpu());
    EXPECT_TRUE(bitrl::rl::algos::pg::ReinforceConfig{}.device.is_cpu());
}

TEST(TestTorchDevice, AdaptorMakesTensorsOnEachDevice)
{
    for (const auto device : available_devices())
    {
        SCOPED_TRACE(device.str());

        const std::vector<real_t> reals{1.5, -2.0, 3.25};
        const auto r = TorchAdaptor::to_torch(reals, device);
        EXPECT_EQ(r.device(), device);
        EXPECT_EQ(r.scalar_type(), torch::kFloat64);
        EXPECT_EQ(TorchAdaptor::to_vector<real_t>(r), reals);

        const std::vector<float> floats{0.5f, 4.0f};
        const auto f = TorchAdaptor::to_torch(floats, device, true);
        EXPECT_EQ(f.device(), device);
        EXPECT_TRUE(f.requires_grad());
        EXPECT_TRUE(f.is_leaf());
        EXPECT_EQ(TorchAdaptor::to_vector<float>(f.detach()), floats);

        const std::vector<uint_t> indices{0, 2, 7};
        const auto i = TorchAdaptor::to_torch(indices, device);
        EXPECT_EQ(i.device(), device);
        EXPECT_EQ(i.scalar_type(), torch::kLong);
        EXPECT_EQ(TorchAdaptor::to_vector<uint_t>(i), indices);

        const std::vector<bool> flags{true, false, true};
        const auto b = TorchAdaptor::to_torch(flags, device);
        EXPECT_EQ(b.device(), device);
        EXPECT_EQ(b.scalar_type(), torch::kBool);
        EXPECT_EQ(b.sum().item<lint_t>(), 2);

        const std::vector<std::vector<real_t>> rows{{1.0, 2.0}, {3.0, 4.0}};
        const auto s = TorchAdaptor::stack(rows, device);
        EXPECT_EQ(s.device(), device);
        EXPECT_EQ(s.sizes(), (torch::IntArrayRef{2, 2}));
        EXPECT_DOUBLE_EQ(s[1][0].item<real_t>(), 3.0);

        const auto c = TorchAdaptor::cat(reals, device);
        EXPECT_EQ(c.device(), device);
        EXPECT_EQ(TorchAdaptor::to_vector<real_t>(c), reals);
    }
}

TEST(TestTorchDevice, AdaptorCopiesSoTheVectorMayGoAway)
{
    for (const auto device : available_devices())
    {
        SCOPED_TRACE(device.str());
        std::vector<real_t> values{1.0, 2.0};
        const auto t = TorchAdaptor::to_torch(values, device);
        values[0] = 100.0;
        EXPECT_DOUBLE_EQ(t[0].item<real_t>(), 1.0);
    }
}
