#ifndef BITRL_RL_ALGORITHMS_POMDP_POMCP_H
#define BITRL_RL_ALGORITHMS_POMDP_POMCP_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/pomdp_concepts.h"
#include "bitrl/rl/algorithms/mc/mc_tree_search_solver.h"

#include <cmath>
#include <concepts>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::algos::pomdp
{

///
/// \brief What POMCP needs from an environment: a simulator of the process it can copy, start
/// from any seed and put in any hidden state.
///
/// reset(seed) starts an episode, the same one for the same seed, and set_hidden_state() then
/// puts the process in a state the agent believes possible. step() returns a time step with the
/// reward, whether the episode ended and the observation, which POMCP compares with ==.
/// DiscretePOMDPEnv, and so Tiger, TMaze and Hallway, are such environments.
///
template <typename Env>
concept pomcp_env_concept = std::copy_constructible<Env> &&
    envs::pomdp::partially_observable_env_concept<Env> &&
    std::equality_comparable<typename Env::observation_type> &&
    requires(Env env, const Env &c, typename Env::action_type a, typename Env::hidden_state_type s,
             uint_t seed)
{
    {
        c.n_actions()
        } -> std::convertible_to<uint_t>;
    env.reset(seed);
    env.set_hidden_state(s);
    {
        env.step(a).reward()
        } -> std::convertible_to<real_t>;
    {
        env.step(a).done()
        } -> std::convertible_to<bool>;
    {
        env.step(a).observation()
        } -> std::convertible_to<typename Env::observation_type>;
};

///
/// \brief The configuration of POMCP
///
struct POMCPConfig
{
    ///
    /// \brief How many simulations plan() runs before it picks an action
    ///
    uint_t n_simulations{1000};

    ///
    /// \brief The most steps a simulation looks ahead, in the tree and in the rollout after it.
    /// With the discount gamma, steps past about log(0.01) / log(gamma) add less than 1% of a
    /// reward
    ///
    uint_t max_depth{50};

    ///
    /// \brief How much UCB favours actions that were tried less. It has the units of the
    /// returns: the difference between the largest and the smallest return is a good start
    ///
    real_t exploration{1.0};

    ///
    /// \brief The discount of the returns
    ///
    real_t gamma{0.95};

    ///
    /// \brief How many particles start() draws for the first belief, and update() keeps the
    /// belief up to
    ///
    uint_t n_particles{1000};

    ///
    /// \brief The most simulated steps start() and update() try, to find particles that agree
    /// with an observation
    ///
    uint_t max_tries{100000};

    ///
    /// \brief The seed of the simulations, of the rollouts and of the particles drawn
    ///
    uint_t seed{42};
};

///
/// \brief Partially observable Monte Carlo planning, POMCP (Silver and Veness, 2010).
///
/// POMCP is Monte Carlo tree search over histories. It needs no model of the process, only a
/// simulator of it: the environment, copied. Its belief is a set of particles, hidden states
/// the process may be in, and its tree branches on actions and then on the observations that
/// follow them.
///
/// - start(env, o) draws the first belief: it starts copies of env from different seeds and
///   keeps the hidden states of those whose first observation is o.
/// - plan() runs config().n_simulations simulations. Each draws a particle from the belief,
///   puts the simulator in it and walks down the tree, picking actions by their upper
///   confidence bound (UCB) and following the observations the simulator returns. Where the
///   tree ends it adds a node and goes on with the rollout policy. Every node the simulation
///   passes keeps the state it was in there, a particle of the belief of that history, and every
///   action it took there scores the discounted return that followed. plan() returns the action
///   of the root with the largest mean return.
/// - update(a, o), after the agent took a and saw o, makes the node of that history the root.
///   Its particles are the belief; update() adds more, by simulating a from the particles of
///   the old root and keeping the states that gave o, until there are config().n_particles or
///   it has tried config().max_tries times.
///
/// The belief can run out of particles, when the agent sees an observation no simulation gave;
/// update() then throws std::runtime_error. More particles, more tries or more simulations make
/// that less likely.
///
/// The rollout policy is called as policy(env, generator), with the simulator and a
/// std::mt19937, as in mc::MCTSSolver.
///
template <pomcp_env_concept EnvTp, typename RolloutPolicy = mc::UniformRolloutPolicy> class POMCP
{
  public:
    typedef EnvTp env_type;
    typedef typename env_type::action_type action_type;
    typedef typename env_type::observation_type observation_type;
    typedef typename env_type::hidden_state_type hidden_state_type;

    ///
    /// \brief The statistics of an action at the root
    ///
    struct ActionStats
    {
        /// how many simulations took the action
        uint_t visits{0};
        /// the mean discounted return that followed it
        real_t value{0.0};
    };

    explicit POMCP(const POMCPConfig &config, RolloutPolicy rollout_policy = RolloutPolicy());

    ///
    /// \brief Start an episode: copy env as the simulator and draw the first belief, the hidden
    /// states whose first observation is `first`. Throws std::runtime_error if none is found
    ///
    void start(const env_type &env, const observation_type &first);

    ///
    /// \brief Run the simulations from the belief and return the action with the largest mean
    /// return. Throws std::logic_error before start()
    ///
    action_type plan();

    ///
    /// \brief The agent took `action` and saw `observation`: move the root and update the
    /// belief. Call it only while the episode goes on: a particle is never a state that ended
    /// it. Throws std::runtime_error if no particle agrees with the observation
    ///
    void update(const action_type &action, const observation_type &observation);

    ///
    /// \brief The particles of the belief, the hidden states the process may be in
    ///
    const std::vector<hidden_state_type> &particles() const;

    ///
    /// \brief The statistics of every action at the root, from the simulations so far
    ///
    std::vector<ActionStats> action_stats() const;

    ///
    /// \brief The simulations that passed through the root, those of this step's plan() and
    /// those of earlier steps that went down to it
    ///
    uint_t root_visits() const;

    const POMCPConfig &config() const noexcept { return config_; }

  private:
    struct HistoryNode;

    struct ActionNode
    {
        uint_t visits{0};
        real_t value{0.0};
        std::vector<std::pair<observation_type, std::unique_ptr<HistoryNode>>> children;
    };

    struct HistoryNode
    {
        uint_t visits{0};
        std::vector<hidden_state_type> particles;
        std::vector<ActionNode> actions;
    };

    POMCPConfig config_;
    RolloutPolicy rollout_policy_;
    std::mt19937 generator_;
    std::optional<env_type> simulator_;
    std::unique_ptr<HistoryNode> root_;

    void check_started_(const char *what) const;
    uint_t next_seed_() { return static_cast<uint_t>(generator_()); }
    void put_simulator_in_(const hidden_state_type &s);
    real_t simulate_(HistoryNode &node, uint_t depth);
    real_t rollout_(uint_t depth);
    uint_t select_(const HistoryNode &node);
    static HistoryNode &child_(ActionNode &action, const observation_type &o);
};

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
POMCP<EnvTp, RolloutPolicy>::POMCP(const POMCPConfig &config, RolloutPolicy rollout_policy)
    : config_(config), rollout_policy_(std::move(rollout_policy)), generator_(config.seed)
{
    if (config_.n_simulations == 0 || config_.max_depth == 0 || config_.n_particles == 0 ||
        config_.max_tries == 0)
    {
        throw std::invalid_argument(
            "POMCP: n_simulations, max_depth, n_particles and max_tries must be positive");
    }
    if (!(config_.gamma > 0.0 && config_.gamma <= 1.0) || !(config_.exploration >= 0.0))
    {
        throw std::invalid_argument("POMCP: gamma must be in (0, 1] and exploration not negative");
    }
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
void POMCP<EnvTp, RolloutPolicy>::check_started_(const char *what) const
{
    if (!root_)
    {
        throw std::logic_error(std::string("POMCP: call start() before ") + what);
    }
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
void POMCP<EnvTp, RolloutPolicy>::start(const env_type &env, const observation_type &first)
{
    simulator_.emplace(env);
    auto root = std::make_unique<HistoryNode>();
    root->particles.reserve(config_.n_particles);
    for (uint_t t = 0; t < config_.max_tries && root->particles.size() < config_.n_particles; ++t)
    {
        const auto step = simulator_->reset(next_seed_());
        if (!step.done() && step.observation() == first)
        {
            root->particles.push_back(simulator_->hidden_state());
        }
    }
    if (root->particles.empty())
    {
        root_.reset();
        throw std::runtime_error("POMCP: no state of the environment gives the first observation");
    }
    root_ = std::move(root);
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
void POMCP<EnvTp, RolloutPolicy>::put_simulator_in_(const hidden_state_type &s)
{
    // a new seed for every simulation: a copy of the environment would repeat its random numbers
    simulator_->reset(next_seed_());
    simulator_->set_hidden_state(s);
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
typename POMCP<EnvTp, RolloutPolicy>::action_type POMCP<EnvTp, RolloutPolicy>::plan()
{
    check_started_("plan()");
    const auto &particles = root_->particles;
    for (uint_t i = 0; i < config_.n_simulations; ++i)
    {
        std::uniform_int_distribution<std::size_t> pick(0, particles.size() - 1);
        put_simulator_in_(particles[pick(generator_)]);
        simulate_(*root_, 0);
    }

    uint_t best = 0;
    for (uint_t a = 1; a < root_->actions.size(); ++a)
    {
        const auto &x = root_->actions[a];
        const auto &b = root_->actions[best];
        if (x.visits > 0 && (b.visits == 0 || x.value > b.value))
        {
            best = a;
        }
    }
    return static_cast<action_type>(best);
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
uint_t POMCP<EnvTp, RolloutPolicy>::select_(const HistoryNode &node)
{
    // every action once, in a random order, then the largest upper confidence bound
    std::vector<uint_t> untried;
    for (uint_t a = 0; a < node.actions.size(); ++a)
    {
        if (node.actions[a].visits == 0)
        {
            untried.push_back(a);
        }
    }
    if (!untried.empty())
    {
        std::uniform_int_distribution<std::size_t> pick(0, untried.size() - 1);
        return untried[pick(generator_)];
    }

    const real_t log_n = std::log(static_cast<real_t>(node.visits));
    uint_t best = 0;
    real_t best_ucb = -std::numeric_limits<real_t>::infinity();
    for (uint_t a = 0; a < node.actions.size(); ++a)
    {
        const auto &x = node.actions[a];
        const real_t ucb =
            x.value + config_.exploration * std::sqrt(log_n / static_cast<real_t>(x.visits));
        if (ucb > best_ucb)
        {
            best_ucb = ucb;
            best = a;
        }
    }
    return best;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
typename POMCP<EnvTp, RolloutPolicy>::HistoryNode &
POMCP<EnvTp, RolloutPolicy>::child_(ActionNode &action, const observation_type &o)
{
    for (auto &[obs, node] : action.children)
    {
        if (obs == o)
        {
            return *node;
        }
    }
    action.children.emplace_back(o, std::make_unique<HistoryNode>());
    return *action.children.back().second;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
real_t POMCP<EnvTp, RolloutPolicy>::simulate_(HistoryNode &node, uint_t depth)
{
    if (depth >= config_.max_depth)
    {
        return 0.0;
    }

    // a history the tree has not seen: add its actions and estimate it with a rollout
    if (node.actions.empty())
    {
        node.actions.resize(static_cast<uint_t>(simulator_->n_actions()));
        node.visits += 1;
        return rollout_(depth);
    }

    const auto a = select_(node);
    const auto step = simulator_->step(static_cast<action_type>(a));
    real_t g = step.reward();
    if (!step.done())
    {
        auto &next = child_(node.actions[a], step.observation());
        if (next.particles.size() < config_.n_particles)
        {
            next.particles.push_back(simulator_->hidden_state());
        }
        g += config_.gamma * simulate_(next, depth + 1);
    }

    auto &stats = node.actions[a];
    node.visits += 1;
    stats.visits += 1;
    stats.value += (g - stats.value) / static_cast<real_t>(stats.visits);
    return g;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
real_t POMCP<EnvTp, RolloutPolicy>::rollout_(uint_t depth)
{
    real_t g = 0.0;
    real_t discount = 1.0;
    for (; depth < config_.max_depth; ++depth)
    {
        const auto step = simulator_->step(rollout_policy_(*simulator_, generator_));
        g += discount * step.reward();
        discount *= config_.gamma;
        if (step.done())
        {
            break;
        }
    }
    return g;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
void POMCP<EnvTp, RolloutPolicy>::update(const action_type &action,
                                         const observation_type &observation)
{
    check_started_("update()");
    const auto a = static_cast<uint_t>(action);
    if (a >= static_cast<uint_t>(simulator_->n_actions()))
    {
        throw std::invalid_argument("POMCP: no action " + std::to_string(a));
    }

    // the node of the new history, if a simulation reached it, becomes the root
    std::unique_ptr<HistoryNode> next;
    if (a < root_->actions.size())
    {
        for (auto &[obs, node] : root_->actions[a].children)
        {
            if (obs == observation)
            {
                next = std::move(node);
                break;
            }
        }
    }
    if (!next)
    {
        next = std::make_unique<HistoryNode>();
    }

    // more particles: the states the old belief moves to under the action, when they give the
    // observation
    const auto &old = root_->particles;
    std::uniform_int_distribution<std::size_t> pick(0, old.size() - 1);
    for (uint_t t = 0; t < config_.max_tries && next->particles.size() < config_.n_particles; ++t)
    {
        put_simulator_in_(old[pick(generator_)]);
        const auto step = simulator_->step(action);
        if (!step.done() && step.observation() == observation)
        {
            next->particles.push_back(simulator_->hidden_state());
        }
    }
    if (next->particles.empty())
    {
        throw std::runtime_error(
            "POMCP: no particle agrees with the observation; the belief is lost");
    }
    root_ = std::move(next);
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
const std::vector<typename POMCP<EnvTp, RolloutPolicy>::hidden_state_type> &
POMCP<EnvTp, RolloutPolicy>::particles() const
{
    check_started_("particles()");
    return root_->particles;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
std::vector<typename POMCP<EnvTp, RolloutPolicy>::ActionStats>
POMCP<EnvTp, RolloutPolicy>::action_stats() const
{
    check_started_("action_stats()");
    std::vector<ActionStats> stats(static_cast<uint_t>(simulator_->n_actions()));
    for (uint_t a = 0; a < root_->actions.size(); ++a)
    {
        stats[a] = {root_->actions[a].visits, root_->actions[a].value};
    }
    return stats;
}

template <pomcp_env_concept EnvTp, typename RolloutPolicy>
uint_t POMCP<EnvTp, RolloutPolicy>::root_visits() const
{
    check_started_("root_visits()");
    return root_->visits;
}

} // namespace rl::algos::pomdp
} // namespace bitrl

#endif // BITRL_RL_ALGORITHMS_POMDP_POMCP_H
