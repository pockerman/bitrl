#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace bitrl
{
namespace rl::algos::pomdp
{

DiscreteBelief::DiscreteBelief(const envs::pomdp::DiscretePOMDPModel &model)
    : model_(&model), b_(model.initial_belief())
{
}

DiscreteBelief::DiscreteBelief(const envs::pomdp::DiscretePOMDPModel &model,
                               std::vector<real_t> belief)
    : model_(&model), b_(std::move(belief))
{
    if (b_.size() != model.n_states())
    {
        throw std::invalid_argument("DiscreteBelief: the belief needs a probability for each "
                                    "state");
    }
    real_t sum = 0.0;
    for (const auto p : b_)
    {
        if (!(p >= 0.0))
        {
            throw std::invalid_argument("DiscreteBelief: a probability is negative");
        }
        sum += p;
    }
    if (std::abs(sum - 1.0) > 1.0e-9)
    {
        throw std::invalid_argument("DiscreteBelief: the belief does not sum to 1");
    }
}

real_t DiscreteBelief::start(uint_t o)
{
    const auto &m = *model_;
    if (o >= m.n_observations())
    {
        throw std::out_of_range("DiscreteBelief: no observation " + std::to_string(o));
    }
    std::vector<real_t> b = m.initial_belief();
    real_t total = 0.0;
    for (uint_t s = 0; s < m.n_states(); ++s)
    {
        b[s] *= m.initial_observation(s, o);
        total += b[s];
    }
    if (total <= 0.0)
    {
        throw std::domain_error("DiscreteBelief: the model never starts with observation " +
                                std::to_string(o));
    }
    for (auto &p : b)
    {
        p /= total;
    }
    b_ = std::move(b);
    return total;
}

std::vector<real_t> DiscreteBelief::updated(const envs::pomdp::DiscretePOMDPModel &m,
                                            const std::vector<real_t> &b, uint_t a, uint_t o,
                                            real_t &p_o)
{
    const uint_t n = m.n_states();
    std::vector<real_t> next(n, 0.0);
    real_t total = 0.0;
    for (uint_t s_next = 0; s_next < n; ++s_next)
    {
        const real_t z = m.observation(a, s_next, o);
        if (z == 0.0)
        {
            continue;
        }
        real_t predicted = 0.0;
        for (uint_t s = 0; s < n; ++s)
        {
            predicted += m.transition(s, a, s_next) * b[s];
        }
        next[s_next] = z * predicted;
        total += next[s_next];
    }
    p_o = total;
    if (total > 0.0)
    {
        for (auto &p : next)
        {
            p /= total;
        }
    }
    return next;
}

real_t DiscreteBelief::update(uint_t a, uint_t o)
{
    const auto &m = *model_;
    if (a >= m.n_actions() || o >= m.n_observations())
    {
        throw std::out_of_range("DiscreteBelief: no action " + std::to_string(a) +
                                " or no observation " + std::to_string(o));
    }
    real_t p_o = 0.0;
    auto next = updated(m, b_, a, o, p_o);
    if (p_o <= 0.0)
    {
        throw std::domain_error("DiscreteBelief: the belief gives observation " +
                                std::to_string(o) + " after action " + std::to_string(a) +
                                " no probability");
    }
    b_ = std::move(next);
    return p_o;
}

uint_t DiscreteBelief::most_likely() const
{
    uint_t best = 0;
    for (uint_t s = 1; s < b_.size(); ++s)
    {
        if (b_[s] > b_[best])
        {
            best = s;
        }
    }
    return best;
}

real_t DiscreteBelief::entropy() const
{
    real_t h = 0.0;
    for (const auto p : b_)
    {
        if (p > 0.0)
        {
            h -= p * std::log2(p);
        }
    }
    return h;
}

} // namespace rl::algos::pomdp
} // namespace bitrl
