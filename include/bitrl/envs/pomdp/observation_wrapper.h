#ifndef BITRL_ENVS_POMDP_OBSERVATION_WRAPPER_H
#define BITRL_ENVS_POMDP_OBSERVATION_WRAPPER_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/envs/time_step.h"

#include <any>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

namespace detail
{
/// The hidden state of an environment: its own, if it has one, else what it returns, the state
template <typename Env> struct HiddenStateOf
{
    typedef typename Env::state_type type;
};

template <partially_observable_env_concept Env> struct HiddenStateOf<Env>
{
    typedef typename Env::hidden_state_type type;
};
} // namespace detail

///
/// \brief The base of the wrappers that change what an environment lets the agent see.
///
/// A wrapper holds the environment it wraps, `Env`, and is an environment itself: it has
/// make(), reset(), step() and close(), and its time steps carry its own observation, with
/// the reward, the type, the discount and the information of the wrapped environment's time
/// step. So any solver that takes an environment takes a wrapper, and wrappers wrap each
/// other: `ObservationHistory<MaskObservation<CartPole>>` hides the velocities of CartPole and
/// then gives the agent the last few observations.
///
/// A wrapper is partially observable, see partially_observable_env_concept. Its
/// hidden_state() is the state of the innermost environment, whatever the wrappers between.
///
/// `Derived` implements
///
/// - `observation_type begin_episode_(const inner_observation_type &, std::optional<uint_t> seed)`,
///   the first observation of an episode; `seed` is the seed of reset(seed), if it had one
/// - `observation_type observe_(const inner_observation_type &)`, every other observation
///
template <typename Derived, typename Env, typename ObservationType> class ObservationWrapper
{
  public:
    /// The environment the wrapper wraps
    typedef Env env_type;

    /// What the agent sees
    typedef ObservationType observation_type;

    /// What the solvers give the agent: the observation
    typedef ObservationType state_type;

    typedef TimeStep<ObservationType> time_step_type;

    typedef typename Env::action_type action_type;

    /// What the wrapped environment returns
    typedef typename Env::state_type inner_observation_type;

    /// The state of the innermost environment
    typedef typename detail::HiddenStateOf<Env>::type hidden_state_type;

    ///
    /// \brief Make the wrapped environment
    ///
    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options)
    {
        env_.make(version, make_options, reset_options);
    }

    void close() { env_.close(); }

    bool is_created() const { return env_.is_created(); }

    ///
    /// \brief Start an episode
    ///
    time_step_type reset() { return begin_(env_.reset(), std::nullopt); }

    ///
    /// \brief Start an episode from the start that `seed` gives, if the wrapped environment
    /// takes a seed. The same seed gives the same episode, observations included.
    ///
    time_step_type reset(uint_t seed) requires requires(Env &e, uint_t s) { e.reset(s); }
    {
        return begin_(env_.reset(seed), seed);
    }

    ///
    /// \brief Act in the wrapped environment and observe what follows
    ///
    time_step_type step(const action_type &action)
    {
        const auto inner = env_.step(action);
        last_inner_ = inner.observation();
        return wrap_(inner, derived_().observe_(last_inner_));
    }

    ///
    /// \brief The state of the innermost environment, which the agent does not see
    ///
    hidden_state_type hidden_state() const
    {
        if constexpr (partially_observable_env_concept<Env>)
        {
            return env_.hidden_state();
        }
        else
        {
            return last_inner_;
        }
    }

    ///
    /// \brief The number of actions, if the wrapped environment says
    ///
    uint_t n_actions() const requires requires(const Env &e) { e.n_actions(); }
    {
        return env_.n_actions();
    }

    ///
    /// \brief The wrapped environment
    ///
    Env &env() noexcept { return env_; }
    const Env &env() const noexcept { return env_; }

  protected:
    explicit ObservationWrapper(Env env) : env_(std::move(env)) {}

  private:
    Derived &derived_() noexcept { return static_cast<Derived &>(*this); }

    template <typename InnerTimeStep>
    time_step_type begin_(const InnerTimeStep &inner, std::optional<uint_t> seed)
    {
        last_inner_ = inner.observation();
        return wrap_(inner, derived_().begin_episode_(last_inner_, seed));
    }

    template <typename InnerTimeStep>
    static time_step_type wrap_(const InnerTimeStep &inner, observation_type observation)
    {
        auto info = inner.info();
        return time_step_type(inner.type(), inner.reward(), observation, inner.discount(),
                              std::move(info));
    }

    Env env_;
    inner_observation_type last_inner_{};
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_OBSERVATION_WRAPPER_H
