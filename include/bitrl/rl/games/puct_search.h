#ifndef BITRL_RL_GAMES_PUCT_SEARCH_H
#define BITRL_RL_GAMES_PUCT_SEARCH_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/two_player_game.h"

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::games
{

///
/// \brief What an evaluator says about a position: a prior probability for every move, indexed by
/// move from 0 to n_moves() - 1 (only those of legal moves are used), and the value of the position
/// for the player to move, between -1 and 1
///
struct Evaluation
{
    std::vector<real_t> priors;
    real_t value{0.0};
};

///
/// \brief Something that evaluates a position of a game that is not over: a neural network in
/// AlphaZero, random playouts in plain Monte Carlo tree search
///
template <typename E, typename Game>
concept game_evaluator = envs::board_games::two_player_game<Game> &&
    requires(E evaluator, const Game &game)
{
    {
        evaluator.evaluate(game)
        } -> std::convertible_to<Evaluation>;
};

///
/// \brief Uniform priors and the mean outcome of random playouts: with it, PUCTSearch is plain
/// Monte Carlo tree search
///
template <envs::board_games::two_player_game Game> class RolloutEvaluator
{
  public:
    explicit RolloutEvaluator(uint_t n_rollouts = 1, uint_t seed = 42)
        : n_rollouts_(n_rollouts), generator_(seed)
    {
        if (n_rollouts_ == 0)
        {
            throw std::invalid_argument("RolloutEvaluator: at least one rollout is needed");
        }
    }

    Evaluation evaluate(const Game &game)
    {
        Evaluation evaluation;
        evaluation.priors.assign(Game::n_moves(), 1.0);
        real_t total = 0.0;
        for (uint_t r = 0; r < n_rollouts_; ++r)
        {
            total += rollout(game);
        }
        evaluation.value = total / static_cast<real_t>(n_rollouts_);
        return evaluation;
    }

  private:
    uint_t n_rollouts_;
    std::mt19937 generator_;

    // the outcome of one random game from a position, for the player to move there
    real_t rollout(Game game)
    {
        const auto player = game.player();
        while (!game.is_over())
        {
            const auto moves = game.legal_moves();
            std::uniform_int_distribution<std::size_t> pick(0, moves.size() - 1);
            game.play(moves[pick(generator_)]);
        }
        return game.player() == player ? game.outcome() : -game.outcome();
    }
};

///
/// \brief The settings of PUCTSearch
///
struct PUCTConfig
{
    /// The number of simulations, paths from the root to a new leaf, per search
    uint_t n_simulations{100};

    /// The weight of the exploration bonus
    real_t c_puct{1.5};

    /// The concentration of the Dirichlet noise mixed into the priors of the root; 0 for no noise
    real_t dirichlet_alpha{0.0};

    /// The share of the noise in the priors of the root, when there is noise
    real_t noise_fraction{0.25};

    /// The seed of the noise
    uint_t seed{42};
};

///
/// \brief What a search found at the root: the visits of every move, indexed by move, and the
/// root's mean value for the player to move
///
struct SearchResult
{
    std::vector<real_t> visits;
    real_t value{0.0};
};

///
/// \brief Monte Carlo tree search with the PUCT rule of AlphaZero
///
/// Each simulation walks from the root, choosing at every node the move that maximises
/// \f$Q(s, a) + c_{\text{puct}} P(s, a) \sqrt{N(s)} / (1 + N(s, a))\f$, until a position that is
/// not in the tree or where the game is over. A new position is evaluated once by the evaluator,
/// which gives its priors \f$P\f$ and its value; a finished game is worth its outcome. The value is
/// then added along the path, negated at every ply, so that every node sees it from the side of the
/// player to move there. \f$Q\f$ of a move not yet tried is 0, a draw, and \f$\sqrt{N(s)}\f$ is
/// taken as 1 before the first visit, so that the first move tried is the one with the highest
/// prior.
///
/// With \ref PUCTConfig::dirichlet_alpha above 0, Dirichlet noise is mixed into the priors of the
/// root, for self-play. Every search builds a new tree.
///
template <envs::board_games::two_player_game Game, game_evaluator<Game> Evaluator> class PUCTSearch
{
  public:
    PUCTSearch(const PUCTConfig &config, Evaluator &evaluator)
        : config_(config), evaluator_(evaluator), generator_(config.seed)
    {
        if (config_.n_simulations == 0)
        {
            throw std::invalid_argument("PUCTSearch: at least one simulation is needed");
        }
    }

    ///
    /// \brief Search from a position where the game is not over
    ///
    SearchResult search(const Game &root)
    {
        if (root.is_over())
        {
            throw std::logic_error("PUCTSearch: the game is over");
        }
        nodes_.clear();
        nodes_.emplace_back(root);
        for (uint_t s = 0; s < config_.n_simulations; ++s)
        {
            simulate();
        }

        SearchResult result;
        result.visits.assign(Game::n_moves(), 0.0);
        const auto &node = nodes_.front();
        real_t visits = 0.0;
        real_t total = 0.0;
        for (std::size_t i = 0; i < node.moves.size(); ++i)
        {
            result.visits[node.moves[i]] = node.visits[i];
            visits += node.visits[i];
            total += node.total[i];
        }
        result.value = visits > 0.0 ? total / visits : root_value_;
        return result;
    }

    ///
    /// \brief The number of positions in the tree of the last search
    ///
    std::size_t n_nodes() const noexcept { return nodes_.size(); }

    const PUCTConfig &config() const noexcept { return config_; }

  private:
    struct Node
    {
        explicit Node(const Game &position) : game(position) {}

        Game game;
        bool expanded{false};
        std::vector<uint_t> moves;
        std::vector<real_t> priors;
        std::vector<real_t> visits;
        std::vector<real_t> total;
        std::vector<std::ptrdiff_t> children;
    };

    PUCTConfig config_;
    Evaluator &evaluator_;
    std::mt19937 generator_;
    std::vector<Node> nodes_;
    real_t root_value_{0.0};

    void simulate()
    {
        std::vector<std::pair<std::size_t, std::size_t>> path;
        std::size_t n = 0;
        real_t value = 0.0;
        while (true)
        {
            if (nodes_[n].game.is_over())
            {
                value = nodes_[n].game.outcome();
                break;
            }
            if (!nodes_[n].expanded)
            {
                value = expand(n);
                break;
            }
            const auto i = select(nodes_[n]);
            path.emplace_back(n, i);
            if (nodes_[n].children[i] < 0)
            {
                Game next = nodes_[n].game;
                next.play(nodes_[n].moves[i]);
                // emplace_back may move the nodes: index them, never hold a reference across it
                nodes_.emplace_back(next);
                nodes_[n].children[i] = static_cast<std::ptrdiff_t>(nodes_.size() - 1);
            }
            n = static_cast<std::size_t>(nodes_[n].children[i]);
        }

        // value is for the player to move at the leaf; each edge belongs to the player before it
        for (auto edge = path.rbegin(); edge != path.rend(); ++edge)
        {
            value = -value;
            auto &node = nodes_[edge->first];
            node.visits[edge->second] += 1.0;
            node.total[edge->second] += value;
        }
    }

    // evaluate a new node and store its priors over the legal moves; returns its value
    real_t expand(std::size_t n)
    {
        auto &node = nodes_[n];
        const auto evaluation = evaluator_.evaluate(node.game);
        if (evaluation.priors.size() != Game::n_moves())
        {
            throw std::logic_error("PUCTSearch: the evaluator must give a prior for every move");
        }
        node.moves = node.game.legal_moves();
        const auto n_legal = node.moves.size();
        node.priors.resize(n_legal);
        real_t sum = 0.0;
        for (std::size_t i = 0; i < n_legal; ++i)
        {
            node.priors[i] = std::max(evaluation.priors[node.moves[i]], real_t(0.0));
            sum += node.priors[i];
        }
        for (auto &prior : node.priors)
        {
            prior = sum > 0.0 ? prior / sum : 1.0 / static_cast<real_t>(n_legal);
        }
        if (n == 0)
        {
            root_value_ = evaluation.value;
            if (config_.dirichlet_alpha > 0.0)
            {
                add_noise(node.priors);
            }
        }
        node.visits.assign(n_legal, 0.0);
        node.total.assign(n_legal, 0.0);
        node.children.assign(n_legal, -1);
        node.expanded = true;
        return evaluation.value;
    }

    void add_noise(std::vector<real_t> &priors)
    {
        std::gamma_distribution<real_t> gamma(config_.dirichlet_alpha, 1.0);
        std::vector<real_t> noise(priors.size());
        real_t sum = 0.0;
        for (auto &x : noise)
        {
            x = gamma(generator_);
            sum += x;
        }
        for (std::size_t i = 0; i < priors.size(); ++i)
        {
            const real_t eta =
                sum > 0.0 ? noise[i] / sum : 1.0 / static_cast<real_t>(priors.size());
            priors[i] = (1.0 - config_.noise_fraction) * priors[i] + config_.noise_fraction * eta;
        }
    }

    std::size_t select(const Node &node) const
    {
        real_t parent_visits = 0.0;
        for (const auto v : node.visits)
        {
            parent_visits += v;
        }
        const real_t scale = config_.c_puct * std::sqrt(std::max(parent_visits, real_t(1.0)));
        std::size_t best = 0;
        real_t best_score = -std::numeric_limits<real_t>::infinity();
        for (std::size_t i = 0; i < node.moves.size(); ++i)
        {
            const real_t q = node.visits[i] > 0.0 ? node.total[i] / node.visits[i] : 0.0;
            const real_t score = q + scale * node.priors[i] / (1.0 + node.visits[i]);
            if (score > best_score)
            {
                best_score = score;
                best = i;
            }
        }
        return best;
    }
};

///
/// \brief A policy from the visits of a search: proportional to \f$N(s, a)^{1/\tau}\f$ for a
/// temperature \f$\tau > 0\f$; for \f$\tau = 0\f$ the most visited moves share the probability
///
inline std::vector<real_t> visit_policy(const std::vector<real_t> &visits, real_t temperature)
{
    std::vector<real_t> policy(visits.size(), 0.0);
    const real_t most = visits.empty() ? 0.0 : *std::max_element(visits.begin(), visits.end());
    if (most <= 0.0)
    {
        throw std::logic_error("visit_policy: no move was visited");
    }
    real_t sum = 0.0;
    for (std::size_t i = 0; i < visits.size(); ++i)
    {
        if (temperature <= 0.0)
        {
            policy[i] = visits[i] == most ? 1.0 : 0.0;
        }
        else
        {
            // divided by the most visits first, so that a low temperature does not overflow
            policy[i] = visits[i] > 0.0 ? std::pow(visits[i] / most, 1.0 / temperature) : 0.0;
        }
        sum += policy[i];
    }
    for (auto &p : policy)
    {
        p /= sum;
    }
    return policy;
}

///
/// \brief A move drawn from a policy over the moves
///
template <typename Generator>
uint_t sample_move(const std::vector<real_t> &policy, Generator &generator)
{
    std::discrete_distribution<uint_t> draw(policy.begin(), policy.end());
    return draw(generator);
}

///
/// \brief A player that searches with PUCTSearch before every move and plays the move drawn from
/// the visits at a temperature: by default 0, the most visited move, ties broken at random
///
template <envs::board_games::two_player_game Game, game_evaluator<Game> Evaluator> class PUCTPlayer
{
  public:
    PUCTPlayer(const PUCTConfig &config, Evaluator &evaluator, real_t temperature = 0.0)
        : search_(config, evaluator), temperature_(temperature), generator_(config.seed + 1)
    {
    }

    uint_t select(const Game &game)
    {
        const auto result = search_.search(game);
        return sample_move(visit_policy(result.visits, temperature_), generator_);
    }

    PUCTSearch<Game, Evaluator> &search() noexcept { return search_; }

  private:
    PUCTSearch<Game, Evaluator> search_;
    real_t temperature_;
    std::mt19937 generator_;
};

} // namespace rl::games
} // namespace bitrl

#endif // BITRL_RL_GAMES_PUCT_SEARCH_H
