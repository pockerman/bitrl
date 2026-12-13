#ifndef BITRL_ENVS_POMDP_DISCRETE_POMDP_MODEL_H
#define BITRL_ENVS_POMDP_DISCRETE_POMDP_MODEL_H

#include "bitrl/base/bitrl_types.h"

#include <vector>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief The model of a partially observable Markov decision process with finitely many
/// states, actions and observations.
///
/// The process is in a state `s` the agent does not see. The agent takes an action `a`, the
/// process moves to `s'` with probability `transition(s, a, s')`, gives the reward
/// `reward(s, a, s')` and the agent sees `o` with probability `observation(a, s', o)`. The
/// first state is drawn from `initial_belief()` and the first observation from
/// `initial_observation(s, o)`.
///
/// A terminal state ends the episode. It must be absorbing: every action keeps the process in
/// it, with no reward. So a solver that sums over the model needs no special case for it.
///
/// The getters do not check their indices: a state must be less than n_states(), an action
/// less than n_actions() and an observation less than n_observations(). The setters check them
/// and throw std::out_of_range. validate() checks that the probabilities make distributions.
///
/// The environments that know their model, such as Tiger, TMaze and Hallway, give it, so that
/// a solver can track the belief, the probability of every state given what the agent saw.
///
class DiscretePOMDPModel
{
  public:
    DiscretePOMDPModel() = default;

    ///
    /// \brief A model with every probability and reward 0, and the uniform initial belief.
    /// Set the probabilities, then validate().
    ///
    DiscretePOMDPModel(uint_t n_states, uint_t n_actions, uint_t n_observations,
                       real_t discount);

    uint_t n_states() const noexcept { return n_states_; }
    uint_t n_actions() const noexcept { return n_actions_; }
    uint_t n_observations() const noexcept { return n_observations_; }

    ///
    /// \brief The discount factor, in (0, 1]
    ///
    real_t discount() const noexcept { return discount_; }

    ///
    /// \brief P(s' | s, a)
    ///
    real_t transition(uint_t s, uint_t a, uint_t s_next) const noexcept
    {
        return transition_[t_index_(s, a, s_next)];
    }

    ///
    /// \brief P(o | a, s'), the probability of seeing `o` after `a` took the process to `s'`
    ///
    real_t observation(uint_t a, uint_t s_next, uint_t o) const noexcept
    {
        return observation_[o_index_(a, s_next, o)];
    }

    ///
    /// \brief P(o | s), the probability of seeing `o` first when the process starts in `s`
    ///
    real_t initial_observation(uint_t s, uint_t o) const noexcept
    {
        return initial_observation_[s * n_observations_ + o];
    }

    ///
    /// \brief The reward of the move from `s` to `s'` with `a`
    ///
    real_t reward(uint_t s, uint_t a, uint_t s_next) const noexcept
    {
        return reward_[t_index_(s, a, s_next)];
    }

    ///
    /// \brief The expected reward of `a` in `s`: the sum over s' of P(s' | s, a) R(s, a, s')
    ///
    real_t expected_reward(uint_t s, uint_t a) const noexcept;

    ///
    /// \brief The probability that the process starts in each state
    ///
    const std::vector<real_t> &initial_belief() const noexcept { return initial_belief_; }

    bool is_terminal(uint_t s) const noexcept { return terminal_[s] != 0; }

    void set_transition(uint_t s, uint_t a, uint_t s_next, real_t p);
    void set_observation(uint_t a, uint_t s_next, uint_t o, real_t p);
    void set_initial_observation(uint_t s, uint_t o, real_t p);

    ///
    /// \brief Set the reward of the move from `s` to `s'` with `a`
    ///
    void set_reward(uint_t s, uint_t a, uint_t s_next, real_t r);

    ///
    /// \brief Set the reward of `a` in `s`, whatever the next state
    ///
    void set_reward(uint_t s, uint_t a, real_t r);

    ///
    /// \brief Set the probability that the process starts in each state, n_states() of them
    ///
    void set_initial_belief(std::vector<real_t> belief);

    ///
    /// \brief Make `s` terminal: every action keeps the process in `s`, with no reward
    ///
    void set_terminal(uint_t s);

    ///
    /// \brief Throw std::invalid_argument if a probability is negative, if the transition,
    /// observation and initial observation probabilities or the initial belief do not sum to 1
    /// within `tolerance`, or if a terminal state is not absorbing
    ///
    void validate(real_t tolerance = 1.0e-9) const;

    ///
    /// \brief Draw the first state from the initial belief, with `u` a uniform number in [0, 1)
    ///
    uint_t sample_initial_state(real_t u) const;

    ///
    /// \brief Draw s' from P(s' | s, a), with `u` a uniform number in [0, 1)
    ///
    uint_t sample_next_state(uint_t s, uint_t a, real_t u) const;

    ///
    /// \brief Draw o from P(o | a, s'), with `u` a uniform number in [0, 1)
    ///
    uint_t sample_observation(uint_t a, uint_t s_next, real_t u) const;

    ///
    /// \brief Draw the first observation from P(o | s), with `u` a uniform number in [0, 1)
    ///
    uint_t sample_initial_observation(uint_t s, real_t u) const;

  private:
    std::size_t t_index_(uint_t s, uint_t a, uint_t s_next) const noexcept
    {
        return (static_cast<std::size_t>(a) * n_states_ + s) * n_states_ + s_next;
    }

    std::size_t o_index_(uint_t a, uint_t s_next, uint_t o) const noexcept
    {
        return (static_cast<std::size_t>(a) * n_states_ + s_next) * n_observations_ + o;
    }

    void check_state_(uint_t s) const;
    void check_action_(uint_t a) const;
    void check_observation_(uint_t o) const;

    uint_t n_states_{0};
    uint_t n_actions_{0};
    uint_t n_observations_{0};
    real_t discount_{1.0};

    std::vector<real_t> transition_;          ///< [a][s][s']
    std::vector<real_t> observation_;         ///< [a][s'][o]
    std::vector<real_t> initial_observation_; ///< [s][o]
    std::vector<real_t> reward_;              ///< [a][s][s']
    std::vector<real_t> initial_belief_;      ///< [s]
    std::vector<char> terminal_;              ///< [s]
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_DISCRETE_POMDP_MODEL_H
