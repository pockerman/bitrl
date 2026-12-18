#ifndef BITRL_RL_IRL_PREFERENCES_H
#define BITRL_RL_IRL_PREFERENCES_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/rl/irl/demonstrations.h"

#include <torch/torch.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief A comparison of two segments of behaviour: the states each segment entered, as vectors,
/// and the probability that the first was preferred, 1 when it was, 0 when the second was and
/// 0.5 for a tie
///
struct Preference
{
    std::vector<std::vector<real_t>> first;
    std::vector<std::vector<real_t>> second;
    real_t label{1.0};
};

///
/// \brief The settings of PreferenceReward
///
struct PreferenceRewardConfig
{
    /// The sizes of the hidden layers, each followed by a tanh; empty for a reward linear in the
    /// inputs
    std::vector<uint_t> hidden;

    real_t learning_rate{1.0e-2};

    /// The passes over the comparisons of a fit()
    uint_t epochs{100};

    /// The comparisons in a step of Adam
    uint_t batch_size{64};

    /// The L2 penalty of Adam on the weights
    real_t weight_decay{0.0};

    /// The seed of the initial weights and of the order of the comparisons
    uint_t seed{0};

    /// The device the network trains and scores on
    torch::Device device{torch::kCPU};
};

/**
 * @class PreferenceReward
 * @brief A reward of the state learned from comparisons of behaviour, by the model of Bradley and
 * Terry: the probability that a segment \f$\sigma^1\f$ is preferred to \f$\sigma^2\f$ is
 * \f[
 * P(\sigma^1 \succ \sigma^2) = \frac{e^{\sum_{s \in \sigma^1} r_\theta(s)}}
 *     {e^{\sum_{s \in \sigma^1} r_\theta(s)} + e^{\sum_{s \in \sigma^2} r_\theta(s)}},
 * \f]
 * and \f$\theta\f$ minimises the cross-entropy between that probability and the labels. This is
 * the reward model of T-REX (Brown et al., 2019), fitted once to ranked demonstrations, and of
 * learning from human preferences (Christiano et al., 2017), fitted again as comparisons come in.
 *
 * The reward is that of entering a state, so a segment is the states its steps entered. It needs
 * no dynamics and no optimal behaviour, only the labels; it is determined up to a constant that
 * cancels between segments of the same length, and its scale is set by how consistent the labels
 * are.
 */
class PreferenceReward
{
  public:
    typedef std::vector<real_t> state_type;

    ///
    /// \brief A reward of states of `n_inputs` components. Throws std::invalid_argument for no
    /// inputs, or settings without epochs or a batch.
    ///
    explicit PreferenceReward(uint_t n_inputs, const PreferenceRewardConfig &config = {});

    ///
    /// \brief Train on `comparisons` for the epochs of the settings, from where the last fit
    /// stopped, and return the mean loss of every epoch. Throws std::invalid_argument for no
    /// comparisons, an empty segment, a state of the wrong size or a label outside [0, 1].
    ///
    std::vector<real_t> fit(const std::vector<Preference> &comparisons);

    ///
    /// \brief The reward of entering `state`
    ///
    real_t reward(const state_type &state) const;

    ///
    /// \brief The probability that the first segment of `comparison` is preferred
    ///
    real_t probability(const Preference &comparison) const;

    ///
    /// \brief The share of the comparisons that are not ties whose preferred segment has the
    /// larger return, 1 when there are none
    ///
    real_t accuracy(const std::vector<Preference> &comparisons) const;

    uint_t n_inputs() const noexcept { return n_inputs_; }
    const PreferenceRewardConfig &config() const noexcept { return config_; }

  private:
    uint_t n_inputs_;
    PreferenceRewardConfig config_;
    // mutable: Sequential::forward is not const, and reward() only reads it
    mutable torch::nn::Sequential net_{nullptr};
    std::unique_ptr<torch::optim::Adam> optimizer_;
    std::mt19937_64 rng_;

    torch::Tensor states_(const std::vector<state_type> &segment) const;
    torch::Tensor return_(const std::vector<state_type> &segment) const;
    void check_(const Preference &comparison) const;
};

inline PreferenceReward::PreferenceReward(uint_t n_inputs, const PreferenceRewardConfig &config)
    : n_inputs_(n_inputs), config_(config), rng_(config.seed)
{
    if (n_inputs_ == 0)
    {
        throw std::invalid_argument("PreferenceReward: needs inputs");
    }
    if (config_.epochs == 0 || config_.batch_size == 0)
    {
        throw std::invalid_argument("PreferenceReward: needs epochs and a batch");
    }
    torch::manual_seed(config_.seed);
    net_ = torch::nn::Sequential();
    auto width = static_cast<int64_t>(n_inputs_);
    for (const auto h : config_.hidden)
    {
        net_->push_back(torch::nn::Linear(width, static_cast<int64_t>(h)));
        net_->push_back(torch::nn::Tanh());
        width = static_cast<int64_t>(h);
    }
    net_->push_back(torch::nn::Linear(width, 1));
    net_->to(config_.device, torch::kDouble);
    optimizer_ = std::make_unique<torch::optim::Adam>(
        net_->parameters(),
        torch::optim::AdamOptions(config_.learning_rate).weight_decay(config_.weight_decay));
}

inline torch::Tensor PreferenceReward::states_(const std::vector<state_type> &segment) const
{
    std::vector<double> values;
    values.reserve(segment.size() * n_inputs_);
    for (const auto &s : segment)
    {
        values.insert(values.end(), s.begin(), s.end());
    }
    return torch::tensor(values, torch::kDouble)
        .reshape({static_cast<int64_t>(segment.size()), static_cast<int64_t>(n_inputs_)})
        .to(config_.device);
}

inline torch::Tensor PreferenceReward::return_(const std::vector<state_type> &segment) const
{
    return net_->forward(states_(segment)).sum();
}

inline void PreferenceReward::check_(const Preference &comparison) const
{
    if (comparison.first.empty() || comparison.second.empty())
    {
        throw std::invalid_argument("PreferenceReward: an empty segment");
    }
    for (const auto *segment : {&comparison.first, &comparison.second})
    {
        for (const auto &s : *segment)
        {
            if (s.size() != n_inputs_)
            {
                throw std::invalid_argument("PreferenceReward: a state of " +
                                            std::to_string(s.size()) + " components, not " +
                                            std::to_string(n_inputs_));
            }
        }
    }
    if (!(comparison.label >= 0.0 && comparison.label <= 1.0))
    {
        throw std::invalid_argument("PreferenceReward: a label outside [0, 1]");
    }
}

inline std::vector<real_t> PreferenceReward::fit(const std::vector<Preference> &comparisons)
{
    if (comparisons.empty())
    {
        throw std::invalid_argument("PreferenceReward: no comparisons");
    }
    for (const auto &c : comparisons)
    {
        check_(c);
    }
    std::vector<std::size_t> order(comparisons.size());
    std::iota(order.begin(), order.end(), 0);
    std::vector<real_t> losses;
    losses.reserve(config_.epochs);
    for (uint_t epoch = 0; epoch < config_.epochs; ++epoch)
    {
        std::shuffle(order.begin(), order.end(), rng_);
        real_t total = 0.0;
        for (std::size_t begin = 0; begin < order.size(); begin += config_.batch_size)
        {
            const auto end = std::min(order.size(), begin + config_.batch_size);
            std::vector<torch::Tensor> logits;
            std::vector<double> labels;
            for (std::size_t i = begin; i < end; ++i)
            {
                const auto &c = comparisons[order[i]];
                logits.push_back(return_(c.first) - return_(c.second));
                labels.push_back(c.label);
            }
            const auto loss = torch::binary_cross_entropy_with_logits(
                torch::stack(logits), torch::tensor(labels, torch::kDouble).to(config_.device),
                /*weight=*/{}, /*pos_weight=*/{}, torch::Reduction::Sum);
            optimizer_->zero_grad();
            (loss / static_cast<double>(end - begin)).backward();
            optimizer_->step();
            total += loss.item<double>();
        }
        losses.push_back(total / static_cast<real_t>(comparisons.size()));
    }
    return losses;
}

inline real_t PreferenceReward::reward(const state_type &state) const
{
    if (state.size() != n_inputs_)
    {
        throw std::invalid_argument("PreferenceReward: a state of the wrong size");
    }
    torch::NoGradGuard no_grad;
    return net_->forward(states_({state})).item<double>();
}

inline real_t PreferenceReward::probability(const Preference &comparison) const
{
    check_(comparison);
    torch::NoGradGuard no_grad;
    return torch::sigmoid(return_(comparison.first) - return_(comparison.second)).item<double>();
}

inline real_t PreferenceReward::accuracy(const std::vector<Preference> &comparisons) const
{
    uint_t right = 0;
    uint_t counted = 0;
    for (const auto &c : comparisons)
    {
        if (c.label == 0.5)
        {
            continue;
        }
        ++counted;
        const bool first = probability(c) > 0.5;
        right += first == (c.label > 0.5) ? 1 : 0;
    }
    return counted == 0 ? 1.0 : static_cast<real_t>(right) / static_cast<real_t>(counted);
}

///
/// \brief Several PreferenceReward models fitted to the same comparisons from different initial
/// weights, as Christiano et al. (2017) use them: the reward is their mean, and the comparisons
/// worth asking about are those on which they disagree most
///
class PreferenceEnsemble
{
  public:
    typedef PreferenceReward::state_type state_type;

    ///
    /// \brief `n_members` models of states of `n_inputs` components, member `k` with the seed
    /// `config.seed + k`. Throws std::invalid_argument for no members, and as PreferenceReward.
    ///
    PreferenceEnsemble(uint_t n_inputs, uint_t n_members, const PreferenceRewardConfig &config = {})
    {
        if (n_members == 0)
        {
            throw std::invalid_argument("PreferenceEnsemble: needs members");
        }
        for (uint_t k = 0; k < n_members; ++k)
        {
            auto c = config;
            c.seed = config.seed + k;
            members_.emplace_back(n_inputs, c);
        }
    }

    ///
    /// \brief Fit every member to `comparisons`, and return the mean loss of the last epoch, on
    /// average over the members
    ///
    real_t fit(const std::vector<Preference> &comparisons)
    {
        real_t loss = 0.0;
        for (auto &m : members_)
        {
            loss += m.fit(comparisons).back();
        }
        return loss / static_cast<real_t>(members_.size());
    }

    ///
    /// \brief The reward of entering `state`, the mean of the members'
    ///
    real_t reward(const state_type &state) const
    {
        real_t r = 0.0;
        for (const auto &m : members_)
        {
            r += m.reward(state);
        }
        return r / static_cast<real_t>(members_.size());
    }

    ///
    /// \brief The variance over the members of the probability that the first segment is
    /// preferred
    ///
    real_t disagreement(const Preference &comparison) const
    {
        std::vector<real_t> p;
        for (const auto &m : members_)
        {
            p.push_back(m.probability(comparison));
        }
        const real_t mean =
            std::accumulate(p.begin(), p.end(), 0.0) / static_cast<real_t>(p.size());
        real_t var = 0.0;
        for (const auto x : p)
        {
            var += (x - mean) * (x - mean);
        }
        return var / static_cast<real_t>(p.size());
    }

    ///
    /// \brief The `n` comparisons of `candidates` with the largest disagreement, all of them when
    /// there are at most `n`; their labels are left as they are, for a labeller to set
    ///
    std::vector<Preference> most_disputed(const std::vector<Preference> &candidates, uint_t n) const
    {
        std::vector<std::pair<real_t, std::size_t>> scored;
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            scored.emplace_back(disagreement(candidates[i]), i);
        }
        std::sort(scored.begin(), scored.end(),
                  [](const auto &a, const auto &b) { return a.first > b.first; });
        std::vector<Preference> chosen;
        for (std::size_t i = 0; i < scored.size() && chosen.size() < n; ++i)
        {
            chosen.push_back(candidates[scored[i].second]);
        }
        return chosen;
    }

    uint_t size() const noexcept { return members_.size(); }
    const PreferenceReward &operator[](uint_t k) const { return members_.at(k); }

  private:
    std::vector<PreferenceReward> members_;
};

///
/// \brief Comparisons drawn from ranked demonstrations, as T-REX draws them (Brown et al., 2019):
/// `n_pairs` times, two demonstrations of different ranks, `ranks[i]` the rank of demonstration
/// `i`, the larger the better, and a segment of each of `length` states, the segment of the better
/// one starting no earlier, in proportion, than the other's, so that it shows at least as much
/// progress. The better segment is the preferred one; which segment comes first is drawn at random.
/// `to_vector` turns a state of the demonstrations into the vector the reward reads. A segment is
/// the states its steps entered.
///
/// A segment that reaches the end of its episode stops there, and is shorter. Between segments of
/// the same length a constant in the reward cancels, so comparisons of them cannot say whether
/// ending an episode is worth more than going on; in a task that ends at a goal the constant
/// decides that, and the shorter segments, which reached the end, teach it.
///
/// Throws std::invalid_argument when there is not a rank a demonstration, when all the ranks are
/// equal, or for a length of 0.
///
template <typename StateType, typename ActionType, typename ToVector>
std::vector<Preference> ranked_pairs(const Demonstrations<StateType, ActionType> &demonstrations,
                                     const std::vector<real_t> &ranks, uint_t n_pairs,
                                     uint_t length, ToVector to_vector, uint_t seed = 0)
{
    if (ranks.size() != demonstrations.size())
    {
        throw std::invalid_argument("ranked_pairs: expected a rank a demonstration");
    }
    if (length == 0)
    {
        throw std::invalid_argument("ranked_pairs: segments need a length");
    }
    if (std::adjacent_find(ranks.begin(), ranks.end(), std::not_equal_to<real_t>()) == ranks.end())
    {
        throw std::invalid_argument("ranked_pairs: the demonstrations all have the same rank");
    }
    std::mt19937_64 rng(seed);
    std::uniform_int_distribution<std::size_t> pick(0, ranks.size() - 1);
    std::uniform_real_distribution<real_t> u(0.0, 1.0);
    const auto segment = [&](const auto &t, std::size_t start, std::size_t n)
    {
        std::vector<std::vector<real_t>> states;
        for (std::size_t k = 0; k < n; ++k)
        {
            // the state the step start + k entered
            states.push_back(to_vector(t.states[start + k + 1]));
        }
        return states;
    };

    std::vector<Preference> pairs;
    pairs.reserve(n_pairs);
    while (pairs.size() < n_pairs)
    {
        auto i = pick(rng);
        auto j = pick(rng);
        if (ranks[i] == ranks[j] || demonstrations[i].n_steps() == 0 ||
            demonstrations[j].n_steps() == 0)
        {
            continue;
        }
        if (ranks[i] > ranks[j])
        {
            std::swap(i, j); // i the worse, j the better
        }
        const auto &worse = demonstrations[i];
        const auto &better = demonstrations[j];
        const auto n_worse = static_cast<std::size_t>(worse.n_steps());
        const auto n_better = static_cast<std::size_t>(better.n_steps());
        const auto draw = [&u, &rng](std::size_t lowest, std::size_t highest)
        {
            const auto k = lowest + static_cast<std::size_t>(
                                        u(rng) * static_cast<real_t>(highest - lowest + 1));
            return std::min(k, highest);
        };
        // the latest starts of a full segment, 0 when the episode is shorter
        const auto last_worse = n_worse > length ? n_worse - length : 0;
        const auto last_better = n_better > length ? n_better - length : 0;
        const auto w = draw(0, last_worse);
        // the better segment starts no earlier, in proportion to the two episodes
        const real_t fraction =
            last_worse == 0 ? 0.0 : static_cast<real_t>(w) / static_cast<real_t>(last_worse);
        const auto b = draw(static_cast<std::size_t>(fraction * static_cast<real_t>(last_better)),
                            last_better);
        const auto n_w = std::min<std::size_t>(length, n_worse - w);
        const auto n_b = std::min<std::size_t>(length, n_better - b);

        Preference p;
        if (u(rng) < 0.5)
        {
            p.first = segment(better, b, n_b);
            p.second = segment(worse, w, n_w);
            p.label = 1.0;
        }
        else
        {
            p.first = segment(worse, w, n_w);
            p.second = segment(better, b, n_b);
            p.label = 0.0;
        }
        pairs.push_back(std::move(p));
    }
    return pairs;
}

///
/// \brief Episodes of `policy` with noise injected, as D-REX makes them (Brown, Goo and Niekum,
/// 2019): at every step, with probability `epsilon`, an action drawn uniformly from the
/// `n_actions` actions instead of the policy's. The more noise, the worse the episodes are
/// assumed to be, which ranks them without anyone ranking. Episodes start from the seeds
/// `first_seed`, `first_seed + 1`, ...; the noise comes from `noise_seed`.
///
template <typename Env, typename Policy>
Demonstrations<typename Env::state_type, typename Env::action_type>
noisy_demonstrations(Env &env, Policy policy, real_t epsilon, uint_t n_actions, uint_t n_episodes,
                     uint_t first_seed = 0, uint_t noise_seed = 0)
{
    if (!(epsilon >= 0.0 && epsilon <= 1.0))
    {
        throw std::invalid_argument("noisy_demonstrations: epsilon must be in [0, 1]");
    }
    std::mt19937_64 rng(noise_seed);
    std::uniform_real_distribution<real_t> u(0.0, 1.0);
    std::uniform_int_distribution<uint_t> random_action(0, n_actions - 1);
    return record_demonstrations(
        env,
        [&](const auto &state) -> typename Env::action_type
        {
            if (u(rng) < epsilon)
            {
                return static_cast<typename Env::action_type>(random_action(rng));
            }
            return policy(state);
        },
        n_episodes, first_seed);
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_PREFERENCES_H
