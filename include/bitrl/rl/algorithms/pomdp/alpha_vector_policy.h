#ifndef BITRL_RL_ALGORITHMS_POMDP_ALPHA_VECTOR_POLICY_H
#define BITRL_RL_ALGORITHMS_POMDP_ALPHA_VECTOR_POLICY_H

#include "bitrl/base/bitrl_types.h"

#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::algos::pomdp
{

///
/// \brief A linear function of the belief, sum_s alpha(s) b(s), and the action it stands for
///
struct AlphaVector
{
    std::vector<real_t> values; ///< alpha(s), for every state s
    uint_t action{0};

    ///
    /// \brief sum_s alpha(s) b(s)
    ///
    real_t dot(const std::vector<real_t> &b) const
    {
        real_t v = 0.0;
        for (std::size_t s = 0; s < values.size(); ++s)
        {
            v += values[s] * b[s];
        }
        return v;
    }
};

///
/// \brief A policy over beliefs, given by alpha vectors: the value of a belief is the largest
/// of the alpha vectors at it, and the action that of the vector that gives it.
///
/// The value of a POMDP over beliefs is piecewise linear and convex, so a set of alpha vectors
/// can stand for it. QMDP gives one for each action; point-based value iteration one for each
/// belief it backs up, at most.
///
class AlphaVectorPolicy
{
  public:
    AlphaVectorPolicy() = default;

    ///
    /// \brief Throws std::invalid_argument if there are no vectors, or if they differ in length
    ///
    explicit AlphaVectorPolicy(std::vector<AlphaVector> vectors) : vectors_(std::move(vectors))
    {
        if (vectors_.empty())
        {
            throw std::invalid_argument("AlphaVectorPolicy: no alpha vectors");
        }
        for (const auto &alpha : vectors_)
        {
            if (alpha.values.size() != vectors_.front().values.size())
            {
                throw std::invalid_argument("AlphaVectorPolicy: the vectors differ in length");
            }
        }
    }

    ///
    /// \brief The value of belief `b`: the largest of the vectors at it
    ///
    real_t value(const std::vector<real_t> &b) const { return vectors_[best_(b)].dot(b); }

    ///
    /// \brief The action for belief `b`: that of the largest of the vectors at it
    ///
    uint_t action(const std::vector<real_t> &b) const { return vectors_[best_(b)].action; }

    const std::vector<AlphaVector> &vectors() const noexcept { return vectors_; }
    std::size_t size() const noexcept { return vectors_.size(); }

  private:
    std::size_t best_(const std::vector<real_t> &b) const
    {
        if (vectors_.empty() || b.size() != vectors_.front().values.size())
        {
            throw std::invalid_argument("AlphaVectorPolicy: the belief does not match");
        }
        std::size_t best = 0;
        real_t v_best = -std::numeric_limits<real_t>::infinity();
        for (std::size_t i = 0; i < vectors_.size(); ++i)
        {
            const real_t v = vectors_[i].dot(b);
            if (v > v_best)
            {
                v_best = v;
                best = i;
            }
        }
        return best;
    }

    std::vector<AlphaVector> vectors_;
};

} // namespace rl::algos::pomdp
} // namespace bitrl

#endif // BITRL_RL_ALGORITHMS_POMDP_ALPHA_VECTOR_POLICY_H
