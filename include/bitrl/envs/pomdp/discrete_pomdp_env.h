#ifndef BITRL_ENVS_POMDP_DISCRETE_POMDP_ENV_H
#define BITRL_ENVS_POMDP_DISCRETE_POMDP_ENV_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/env_base.h"
#include "bitrl/envs/env_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_model.h"
#include "bitrl/envs/time_step.h"

#include <any>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief An environment that runs a DiscretePOMDPModel: the base of Tiger, TMaze and Hallway.
///
/// The agent sees an observation, an integer less than `NObservations`, and takes an action, an
/// integer less than `NActions`. The state is hidden; hidden_state() returns it. The episode
/// ends when the process reaches a terminal state, or is cut short after the `max_steps` make()
/// option, with `"truncated"` true in the information of the last time step. Only the last
/// time step of an episode has `"truncated"` in its information; it is false there when the
/// episode reached a terminal state. Every time step carries the discount of the model.
///
/// reset(seed) starts the same episode for the same seed: the random numbers come from a
/// std::mt19937_64, which gives the same numbers on every platform, and are turned into
/// probabilities without the standard distributions, which do not.
///
/// The environment can be copied, the state and the random numbers with it, and
/// set_hidden_state() puts it in any state: a planner can copy it, put the copy in a state it
/// believes possible and try actions there.
///
/// A derived class builds the model in make() and hands it to make_().
///
template <uint_t NObservations, uint_t NActions>
class DiscretePOMDPEnv
    : public EnvBase<TimeStep<uint_t>, ScalarDiscreteEnv<NObservations, NActions>>
{
  public:
    typedef EnvBase<TimeStep<uint_t>, ScalarDiscreteEnv<NObservations, NActions>> base_type;
    typedef typename base_type::time_step_type time_step_type;
    typedef typename base_type::state_space_type state_space_type;
    typedef typename base_type::action_space_type action_space_type;
    typedef typename base_type::action_type action_type;

    /// What the agent sees, the observation
    typedef typename base_type::state_type state_type;
    typedef state_type observation_type;

    /// The state of the process, which the agent does not see
    typedef uint_t hidden_state_type;

    static constexpr uint_t N_OBSERVATIONS = NObservations;
    static constexpr uint_t N_ACTIONS = NActions;

    void close() override { base_type::close(); }

    ///
    /// \brief Start an episode from the next seed, see EnvBase::last_reset_seed()
    ///
    time_step_type reset() override { return reset(this->next_reset_seed_()); }

    ///
    /// \brief Start an episode: draw the state from the initial belief of the model and the
    /// first observation from it. The same seed gives the same episode.
    ///
    time_step_type reset(uint_t seed);

    ///
    /// \brief Take `action`: the process moves, the agent gets the reward and sees what follows
    ///
    time_step_type step(const action_type &action) override;

    ///
    /// \brief The state of the process, which the agent does not see
    ///
    hidden_state_type hidden_state() const noexcept { return state_; }

    ///
    /// \brief Put the process in state `s`, in the middle of an episode, for a planner that
    /// simulates from a state it believes possible. Throws std::out_of_range for a state that
    /// does not exist.
    ///
    void set_hidden_state(hidden_state_type s);

    ///
    /// \brief The model the environment runs
    ///
    const DiscretePOMDPModel &model() const noexcept { return model_; }

    uint_t n_states() const noexcept { return model_.n_states(); }
    uint_t n_actions() const noexcept { return NActions; }
    uint_t n_observations() const noexcept { return NObservations; }

    ///
    /// \brief The steps after which an episode is cut short
    ///
    uint_t max_steps() const noexcept { return max_steps_; }

    ///
    /// \brief The steps taken in this episode
    ///
    uint_t n_steps() const noexcept { return n_steps_; }

  protected:
    explicit DiscretePOMDPEnv(const std::string &name) : base_type("0", name) {}

    ///
    /// \brief Finish make(): check the model and keep it, and read the `max_steps` option,
    /// `default_max_steps` if it is not given
    ///
    void make_(const std::string &version,
               const std::unordered_map<std::string, std::any> &make_options,
               const std::unordered_map<std::string, std::any> &reset_options,
               DiscretePOMDPModel model, uint_t default_max_steps);

    ///
    /// \brief An option of make(), or `value` if it is not given
    ///
    template <typename T>
    static T option_(const std::unordered_map<std::string, std::any> &options,
                     const std::string &name, const T &value)
    {
        const auto itr = options.find(name);
        return itr == options.end() ? value : std::any_cast<T>(itr->second);
    }

  private:
    /// A uniform number in [0, 1), the same on every platform
    real_t uniform_() { return static_cast<real_t>(rng_() >> 11) * 0x1.0p-53; }

    void check_created_(const char *what) const
    {
        if (!this->is_created())
        {
            throw std::logic_error(this->env_name() + ": call make() before " + what);
        }
    }

    DiscretePOMDPModel model_;
    uint_t state_{0};
    uint_t n_steps_{0};
    uint_t max_steps_{0};
    bool finished_{true};
    std::mt19937_64 rng_;
};

template <uint_t NObservations, uint_t NActions>
void DiscretePOMDPEnv<NObservations, NActions>::make_(
    const std::string &version, const std::unordered_map<std::string, std::any> &make_options,
    const std::unordered_map<std::string, std::any> &reset_options, DiscretePOMDPModel model,
    uint_t default_max_steps)
{
    if (model.n_observations() != NObservations || model.n_actions() != NActions)
    {
        throw std::invalid_argument(this->env_name() +
                                    ": the model has the wrong number of observations or actions");
    }
    model.validate();
    const auto max_steps = option_<uint_t>(make_options, "max_steps", default_max_steps);
    if (max_steps == 0)
    {
        throw std::invalid_argument(this->env_name() + ": max_steps must be positive");
    }
    base_type::make(version, make_options, reset_options);
    model_ = std::move(model);
    max_steps_ = max_steps;
    finished_ = true;
    this->make_created_();
}

template <uint_t NObservations, uint_t NActions>
typename DiscretePOMDPEnv<NObservations, NActions>::time_step_type
DiscretePOMDPEnv<NObservations, NActions>::reset(uint_t seed)
{
    check_created_("reset()");
    rng_.seed(static_cast<std::mt19937_64::result_type>(seed));
    state_ = model_.sample_initial_state(uniform_());
    const auto o = model_.sample_initial_observation(state_, uniform_());
    n_steps_ = 0;
    finished_ = model_.is_terminal(state_);
    this->get_current_time_step_() =
        time_step_type(finished_ ? TimeStepTp::LAST : TimeStepTp::FIRST, 0.0, o, model_.discount());
    return this->get_current_time_step_();
}

template <uint_t NObservations, uint_t NActions>
typename DiscretePOMDPEnv<NObservations, NActions>::time_step_type
DiscretePOMDPEnv<NObservations, NActions>::step(const action_type &action)
{
    check_created_("step()");
    if (finished_)
    {
        throw std::logic_error(this->env_name() + ": the episode has ended, call reset()");
    }
    if (action >= NActions)
    {
        throw std::invalid_argument(this->env_name() + ": no action " + std::to_string(action));
    }
    const auto s = state_;
    state_ = model_.sample_next_state(s, action, uniform_());
    const auto o = model_.sample_observation(action, state_, uniform_());
    const auto r = model_.reward(s, action, state_);
    ++n_steps_;

    const bool terminal = model_.is_terminal(state_);
    const bool truncated = !terminal && n_steps_ >= max_steps_;
    finished_ = terminal || truncated;
    // only the last time step carries "truncated": an empty information map costs nothing to
    // build or copy, and a step is cheap enough that a map on every step was most of its cost
    if (finished_)
    {
        this->get_current_time_step_() = time_step_type(TimeStepTp::LAST, r, o, model_.discount(),
                                                        {{"truncated", std::any(truncated)}});
    }
    else
    {
        this->get_current_time_step_() = time_step_type(TimeStepTp::MID, r, o, model_.discount());
    }
    return this->get_current_time_step_();
}

template <uint_t NObservations, uint_t NActions>
void DiscretePOMDPEnv<NObservations, NActions>::set_hidden_state(hidden_state_type s)
{
    check_created_("set_hidden_state()");
    if (s >= model_.n_states())
    {
        throw std::out_of_range(this->env_name() + ": no state " + std::to_string(s));
    }
    state_ = s;
    finished_ = model_.is_terminal(s);
}

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_DISCRETE_POMDP_ENV_H
