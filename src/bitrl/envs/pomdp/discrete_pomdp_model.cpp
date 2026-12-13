#include "bitrl/envs/pomdp/discrete_pomdp_model.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

namespace
{
// The index that `u`, uniform in [0, 1), falls on in the distribution at(0), ..., at(n - 1).
// Rounding can leave `u` past the sum; then the last index with a nonzero probability.
template <typename At> uint_t sample_(At at, uint_t n, real_t u)
{
    real_t sum = 0.0;
    uint_t last = 0;
    for (uint_t i = 0; i < n; ++i)
    {
        const real_t p = at(i);
        if (p > 0.0)
        {
            sum += p;
            last = i;
            if (u < sum)
            {
                return i;
            }
        }
    }
    return last;
}

void check_distribution_(real_t sum, real_t tolerance, const std::string &what)
{
    if (std::abs(sum - 1.0) > tolerance)
    {
        throw std::invalid_argument("DiscretePOMDPModel: " + what + " sums to " +
                                    std::to_string(sum) + ", not 1");
    }
}

void check_probability_(real_t p, const std::string &what)
{
    if (!(p >= 0.0 && p <= 1.0))
    {
        throw std::invalid_argument("DiscretePOMDPModel: " + what + " is " + std::to_string(p) +
                                    ", not a probability");
    }
}
} // namespace

DiscretePOMDPModel::DiscretePOMDPModel(uint_t n_states, uint_t n_actions, uint_t n_observations,
                                       real_t discount)
    : n_states_(n_states), n_actions_(n_actions), n_observations_(n_observations),
      discount_(discount)
{
    if (n_states == 0 || n_actions == 0 || n_observations == 0)
    {
        throw std::invalid_argument(
            "DiscretePOMDPModel: the numbers of states, actions and observations must be positive");
    }
    if (!(discount > 0.0 && discount <= 1.0))
    {
        throw std::invalid_argument("DiscretePOMDPModel: the discount must be in (0, 1]");
    }
    const std::size_t sas = static_cast<std::size_t>(n_actions) * n_states * n_states;
    transition_.assign(sas, 0.0);
    reward_.assign(sas, 0.0);
    observation_.assign(static_cast<std::size_t>(n_actions) * n_states * n_observations, 0.0);
    initial_observation_.assign(static_cast<std::size_t>(n_states) * n_observations, 0.0);
    initial_belief_.assign(n_states, 1.0 / static_cast<real_t>(n_states));
    terminal_.assign(n_states, 0);
}

real_t DiscretePOMDPModel::expected_reward(uint_t s, uint_t a) const noexcept
{
    real_t r = 0.0;
    for (uint_t s_next = 0; s_next < n_states_; ++s_next)
    {
        r += transition(s, a, s_next) * reward(s, a, s_next);
    }
    return r;
}

void DiscretePOMDPModel::check_state_(uint_t s) const
{
    if (s >= n_states_)
    {
        throw std::out_of_range("DiscretePOMDPModel: state " + std::to_string(s) +
                                " out of range");
    }
}

void DiscretePOMDPModel::check_action_(uint_t a) const
{
    if (a >= n_actions_)
    {
        throw std::out_of_range("DiscretePOMDPModel: action " + std::to_string(a) +
                                " out of range");
    }
}

void DiscretePOMDPModel::check_observation_(uint_t o) const
{
    if (o >= n_observations_)
    {
        throw std::out_of_range("DiscretePOMDPModel: observation " + std::to_string(o) +
                                " out of range");
    }
}

void DiscretePOMDPModel::set_transition(uint_t s, uint_t a, uint_t s_next, real_t p)
{
    check_state_(s);
    check_action_(a);
    check_state_(s_next);
    check_probability_(p, "a transition probability");
    transition_[t_index_(s, a, s_next)] = p;
}

void DiscretePOMDPModel::set_observation(uint_t a, uint_t s_next, uint_t o, real_t p)
{
    check_action_(a);
    check_state_(s_next);
    check_observation_(o);
    check_probability_(p, "an observation probability");
    observation_[o_index_(a, s_next, o)] = p;
}

void DiscretePOMDPModel::set_initial_observation(uint_t s, uint_t o, real_t p)
{
    check_state_(s);
    check_observation_(o);
    check_probability_(p, "an initial observation probability");
    initial_observation_[s * n_observations_ + o] = p;
}

void DiscretePOMDPModel::set_reward(uint_t s, uint_t a, uint_t s_next, real_t r)
{
    check_state_(s);
    check_action_(a);
    check_state_(s_next);
    reward_[t_index_(s, a, s_next)] = r;
}

void DiscretePOMDPModel::set_reward(uint_t s, uint_t a, real_t r)
{
    for (uint_t s_next = 0; s_next < n_states_; ++s_next)
    {
        set_reward(s, a, s_next, r);
    }
}

void DiscretePOMDPModel::set_initial_belief(std::vector<real_t> belief)
{
    if (belief.size() != n_states_)
    {
        throw std::invalid_argument("DiscretePOMDPModel: the initial belief needs a probability "
                                    "for each of the " +
                                    std::to_string(n_states_) + " states");
    }
    for (const auto p : belief)
    {
        check_probability_(p, "an initial belief probability");
    }
    initial_belief_ = std::move(belief);
}

void DiscretePOMDPModel::set_terminal(uint_t s)
{
    check_state_(s);
    terminal_[s] = 1;
    for (uint_t a = 0; a < n_actions_; ++a)
    {
        for (uint_t s_next = 0; s_next < n_states_; ++s_next)
        {
            transition_[t_index_(s, a, s_next)] = s_next == s ? 1.0 : 0.0;
            reward_[t_index_(s, a, s_next)] = 0.0;
        }
    }
}

void DiscretePOMDPModel::validate(real_t tolerance) const
{
    if (n_states_ == 0)
    {
        throw std::invalid_argument("DiscretePOMDPModel: the model is empty");
    }
    real_t b = 0.0;
    for (const auto p : initial_belief_)
    {
        b += p;
    }
    check_distribution_(b, tolerance, "the initial belief");

    for (uint_t s = 0; s < n_states_; ++s)
    {
        const std::string in_s = " in state " + std::to_string(s);
        real_t z = 0.0;
        for (uint_t o = 0; o < n_observations_; ++o)
        {
            z += initial_observation(s, o);
        }
        check_distribution_(z, tolerance, "the initial observation" + in_s);

        for (uint_t a = 0; a < n_actions_; ++a)
        {
            const std::string with_a = " of action " + std::to_string(a);
            real_t t = 0.0;
            real_t o_sum = 0.0;
            for (uint_t k = 0; k < n_states_; ++k)
            {
                t += transition(s, a, k);
            }
            for (uint_t o = 0; o < n_observations_; ++o)
            {
                o_sum += observation(a, s, o);
            }
            check_distribution_(t, tolerance, "the transition" + with_a + in_s);
            check_distribution_(o_sum, tolerance, "the observation" + with_a + " into state " +
                                                      std::to_string(s));
            if (is_terminal(s) &&
                (std::abs(transition(s, a, s) - 1.0) > tolerance || reward(s, a, s) != 0.0))
            {
                throw std::invalid_argument("DiscretePOMDPModel: the terminal state " +
                                            std::to_string(s) +
                                            " must keep the process in it with no reward");
            }
        }
    }
}

uint_t DiscretePOMDPModel::sample_initial_state(real_t u) const
{
    return sample_([this](uint_t i) { return initial_belief_[i]; }, n_states_, u);
}

uint_t DiscretePOMDPModel::sample_next_state(uint_t s, uint_t a, real_t u) const
{
    return sample_([&](uint_t i) { return transition(s, a, i); }, n_states_, u);
}

uint_t DiscretePOMDPModel::sample_observation(uint_t a, uint_t s_next, real_t u) const
{
    return sample_([&](uint_t i) { return observation(a, s_next, i); }, n_observations_, u);
}

uint_t DiscretePOMDPModel::sample_initial_observation(uint_t s, real_t u) const
{
    return sample_([&](uint_t i) { return initial_observation(s, i); }, n_observations_, u);
}

} // namespace envs::pomdp
} // namespace bitrl
