#include "bitrl/rl/algorithms/pomdp/qmdp.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace bitrl
{
namespace rl::algos::pomdp
{

using policies::AlphaVector;
using policies::AlphaVectorPolicy;

QMDPResult qmdp(const envs::pomdp::DiscretePOMDPModel &m, real_t tolerance, uint_t max_iterations)
{
    const uint_t n_s = m.n_states();
    const uint_t n_a = m.n_actions();
    const real_t gamma = m.discount();

    std::vector<real_t> r(n_s * n_a);
    for (uint_t s = 0; s < n_s; ++s)
    {
        for (uint_t a = 0; a < n_a; ++a)
        {
            r[s * n_a + a] = m.expected_reward(s, a);
        }
    }

    QMDPResult result;
    std::vector<real_t> v(n_s, 0.0);
    std::vector<real_t> q(n_s * n_a, 0.0);
    for (uint_t it = 0; it < max_iterations; ++it)
    {
        for (uint_t s = 0; s < n_s; ++s)
        {
            for (uint_t a = 0; a < n_a; ++a)
            {
                real_t future = 0.0;
                for (uint_t k = 0; k < n_s; ++k)
                {
                    future += m.transition(s, a, k) * v[k];
                }
                q[s * n_a + a] = r[s * n_a + a] + gamma * future;
            }
        }
        real_t change = 0.0;
        for (uint_t s = 0; s < n_s; ++s)
        {
            const real_t best = *std::max_element(q.begin() + s * n_a, q.begin() + (s + 1) * n_a);
            change = std::max(change, std::abs(best - v[s]));
            v[s] = best;
        }
        result.iterations = it + 1;
        if (change <= tolerance)
        {
            result.converged = true;
            break;
        }
    }

    std::vector<AlphaVector> alphas(n_a);
    for (uint_t a = 0; a < n_a; ++a)
    {
        alphas[a].action = a;
        alphas[a].values.resize(n_s);
        for (uint_t s = 0; s < n_s; ++s)
        {
            alphas[a].values[s] = q[s * n_a + a];
        }
    }
    result.policy = AlphaVectorPolicy(std::move(alphas));
    result.q = std::move(q);
    return result;
}

} // namespace rl::algos::pomdp
} // namespace bitrl
