#include "bitrl/rl/algorithms/pomdp/pbvi.h"
#include "bitrl/rl/algorithms/pomdp/discrete_belief.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>

namespace bitrl
{
namespace rl::algos::pomdp
{

using policies::AlphaVector;
using policies::AlphaVectorPolicy;

namespace
{
using envs::pomdp::DiscretePOMDPModel;

// a nonzero P(s' | s, a) P(o | a, s')
struct Entry
{
    uint_t s;
    uint_t s_next;
    real_t p;
};

real_t l1(const std::vector<real_t> &x, const std::vector<real_t> &y)
{
    real_t d = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i)
    {
        d += std::abs(x[i] - y[i]);
    }
    return d;
}

real_t distance_to(const std::vector<std::vector<real_t>> &set, const std::vector<real_t> &b)
{
    real_t d = std::numeric_limits<real_t>::infinity();
    for (const auto &x : set)
    {
        d = std::min(d, l1(x, b));
    }
    return d;
}

real_t dot(const std::vector<real_t> &x, const std::vector<real_t> &y)
{
    real_t v = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i)
    {
        v += x[i] * y[i];
    }
    return v;
}

class Solver
{
  public:
    Solver(const DiscretePOMDPModel &m, const PBVIConfig &config)
        : m_(m), config_(config), rng_(config.seed), n_s_(m.n_states()), n_a_(m.n_actions()),
          n_o_(m.n_observations())
    {
        r_.resize(n_a_, std::vector<real_t>(n_s_));
        for (uint_t a = 0; a < n_a_; ++a)
        {
            for (uint_t s = 0; s < n_s_; ++s)
            {
                r_[a][s] = m.expected_reward(s, a);
            }
        }
        entries_.resize(n_a_ * n_o_);
        for (uint_t a = 0; a < n_a_; ++a)
        {
            for (uint_t s = 0; s < n_s_; ++s)
            {
                for (uint_t s_next = 0; s_next < n_s_; ++s_next)
                {
                    const real_t t = m.transition(s, a, s_next);
                    if (t == 0.0)
                    {
                        continue;
                    }
                    for (uint_t o = 0; o < n_o_; ++o)
                    {
                        const real_t z = m.observation(a, s_next, o);
                        if (z > 0.0)
                        {
                            entries_[a * n_o_ + o].push_back({s, s_next, t * z});
                        }
                    }
                }
            }
        }
    }

    PBVIResult solve()
    {
        initial_beliefs_();
        lower_bound_();
        PBVIResult result;
        for (uint_t round = 0; round < config_.n_expansions; ++round)
        {
            for (uint_t i = 0; i < config_.n_backups; ++i)
            {
                backup_();
            }
            result.initial_values.push_back(value_(m_.initial_belief()));
            if (round + 1 < config_.n_expansions)
            {
                expand_();
            }
        }
        result.policy = AlphaVectorPolicy(alphas_);
        result.beliefs = beliefs_;
        return result;
    }

  private:
    real_t uniform_() { return static_cast<real_t>(rng_() >> 11) * 0x1.0p-53; }

    void add_belief_(std::vector<real_t> b)
    {
        if (beliefs_.size() < config_.max_beliefs && distance_to(beliefs_, b) > 1.0e-9)
        {
            beliefs_.push_back(std::move(b));
        }
    }

    // the initial belief, and the belief after each first observation the model can give
    void initial_beliefs_()
    {
        beliefs_.push_back(m_.initial_belief());
        for (uint_t o = 0; o < n_o_; ++o)
        {
            DiscreteBelief b(m_);
            try
            {
                b.start(o);
            }
            catch (const std::domain_error &)
            {
                continue;
            }
            add_belief_(b.probabilities());
        }
    }

    // a vector worth the least reward for ever in every state but the terminal ones
    void lower_bound_()
    {
        real_t r_min = 0.0;
        for (uint_t a = 0; a < n_a_; ++a)
        {
            for (uint_t s = 0; s < n_s_; ++s)
            {
                r_min = std::min(r_min, r_[a][s]);
            }
        }
        AlphaVector alpha;
        alpha.values.assign(n_s_, r_min / (1.0 - m_.discount()));
        for (uint_t s = 0; s < n_s_; ++s)
        {
            if (m_.is_terminal(s))
            {
                alpha.values[s] = 0.0;
            }
        }
        alphas_ = {alpha};
    }

    real_t value_(const std::vector<real_t> &b) const
    {
        real_t v = -std::numeric_limits<real_t>::infinity();
        for (const auto &alpha : alphas_)
        {
            v = std::max(v, alpha.dot(b));
        }
        return v;
    }

    void backup_()
    {
        // g[i][a * n_o + o](s) = sum_s' P(s' | s, a) P(o | a, s') alpha_i(s')
        std::vector<std::vector<std::vector<real_t>>> g(alphas_.size());
        for (std::size_t i = 0; i < alphas_.size(); ++i)
        {
            g[i].assign(n_a_ * n_o_, std::vector<real_t>(n_s_, 0.0));
            for (uint_t ao = 0; ao < n_a_ * n_o_; ++ao)
            {
                for (const auto &e : entries_[ao])
                {
                    g[i][ao][e.s] += e.p * alphas_[i].values[e.s_next];
                }
            }
        }

        const real_t gamma = m_.discount();
        std::vector<AlphaVector> next;
        for (const auto &b : beliefs_)
        {
            AlphaVector best;
            real_t v_best = -std::numeric_limits<real_t>::infinity();
            for (uint_t a = 0; a < n_a_; ++a)
            {
                std::vector<real_t> alpha = r_[a];
                for (uint_t o = 0; o < n_o_; ++o)
                {
                    const uint_t ao = a * n_o_ + o;
                    if (entries_[ao].empty())
                    {
                        continue;
                    }
                    std::size_t i_best = 0;
                    real_t gv_best = -std::numeric_limits<real_t>::infinity();
                    for (std::size_t i = 0; i < g.size(); ++i)
                    {
                        const real_t gv = dot(g[i][ao], b);
                        if (gv > gv_best)
                        {
                            gv_best = gv;
                            i_best = i;
                        }
                    }
                    for (uint_t s = 0; s < n_s_; ++s)
                    {
                        alpha[s] += gamma * g[i_best][ao][s];
                    }
                }
                const real_t v = dot(alpha, b);
                if (v > v_best)
                {
                    v_best = v;
                    best.values = std::move(alpha);
                    best.action = a;
                }
            }
            // keep each vector once
            bool known = false;
            for (const auto &alpha : next)
            {
                if (alpha.action == best.action &&
                    l1(alpha.values, best.values) <= 1.0e-12 * (1.0 + std::abs(v_best)))
                {
                    known = true;
                    break;
                }
            }
            if (!known)
            {
                next.push_back(std::move(best));
            }
        }
        alphas_ = std::move(next);
    }

    // for every belief, a belief that can follow it for each action; the farthest from the set
    // joins it
    void expand_()
    {
        const auto current = beliefs_;
        for (const auto &b : current)
        {
            std::vector<real_t> farthest;
            real_t d_far = 0.0;
            for (uint_t a = 0; a < n_a_; ++a)
            {
                const uint_t s = sample_(b);
                const uint_t s_next = m_.sample_next_state(s, a, uniform_());
                const uint_t o = m_.sample_observation(a, s_next, uniform_());
                real_t p_o = 0.0;
                auto next = DiscreteBelief::updated(m_, b, a, o, p_o);
                if (p_o <= 0.0)
                {
                    continue;
                }
                const real_t d = distance_to(beliefs_, next);
                if (d > d_far)
                {
                    d_far = d;
                    farthest = std::move(next);
                }
            }
            if (!farthest.empty())
            {
                add_belief_(std::move(farthest));
            }
        }
    }

    uint_t sample_(const std::vector<real_t> &b)
    {
        const real_t u = uniform_();
        real_t sum = 0.0;
        uint_t last = 0;
        for (uint_t s = 0; s < n_s_; ++s)
        {
            if (b[s] > 0.0)
            {
                sum += b[s];
                last = s;
                if (u < sum)
                {
                    return s;
                }
            }
        }
        return last;
    }

    const DiscretePOMDPModel &m_;
    PBVIConfig config_;
    std::mt19937_64 rng_;
    uint_t n_s_;
    uint_t n_a_;
    uint_t n_o_;
    std::vector<std::vector<real_t>> r_;      // [a][s]
    std::vector<std::vector<Entry>> entries_; // [a * n_o + o]
    std::vector<std::vector<real_t>> beliefs_;
    std::vector<AlphaVector> alphas_;
};
} // namespace

PBVIResult pbvi(const DiscretePOMDPModel &model, const PBVIConfig &config)
{
    if (!(model.discount() < 1.0))
    {
        throw std::invalid_argument("pbvi: the discount must be less than 1");
    }
    if (config.n_expansions == 0 || config.max_beliefs == 0)
    {
        throw std::invalid_argument("pbvi: n_expansions and max_beliefs must be positive");
    }
    return Solver(model, config).solve();
}

} // namespace rl::algos::pomdp
} // namespace bitrl
