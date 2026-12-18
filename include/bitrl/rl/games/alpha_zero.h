#ifndef BITRL_RL_GAMES_ALPHA_ZERO_H
#define BITRL_RL_GAMES_ALPHA_ZERO_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/board_games/two_player_game.h"
#include "bitrl/rl/episode_info.h"
#include "bitrl/rl/games/puct_search.h"

#include <torch/torch.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>
#include <deque>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace bitrl
{
namespace rl::games
{

///
/// \brief A two-player game whose positions a network can read: encode() gives encoded_size()
/// numbers, from the side of the player to move
///
template <typename G>
concept encodable_game = envs::board_games::two_player_game<G> && requires(const G game)
{
    {
        G::encoded_size()
        } -> std::convertible_to<uint_t>;
    {
        game.encode()
        } -> std::convertible_to<std::vector<float>>;
};

///
/// \brief The network of AlphaZero: a fully connected body with ReLU, and two heads on it, the
/// logits of a policy over every move and a value through tanh
///
class PolicyValueNetImpl : public torch::nn::Module
{
  public:
    PolicyValueNetImpl(uint_t n_inputs, uint_t n_moves, const std::vector<uint_t> &hidden)
    {
        body_ = register_module("body", torch::nn::Sequential());
        auto width = static_cast<int64_t>(n_inputs);
        for (const auto h : hidden)
        {
            body_->push_back(torch::nn::Linear(width, static_cast<int64_t>(h)));
            body_->push_back(torch::nn::ReLU());
            width = static_cast<int64_t>(h);
        }
        policy_ =
            register_module("policy", torch::nn::Linear(width, static_cast<int64_t>(n_moves)));
        value_ = register_module("value", torch::nn::Linear(width, 1));
    }

    ///
    /// \brief The logits of the policy, [batch, n_moves], and the values, [batch], of a batch of
    /// encoded positions, [batch, n_inputs]
    ///
    std::pair<torch::Tensor, torch::Tensor> forward(const torch::Tensor &x)
    {
        const auto h = body_->is_empty() ? x : body_->forward(x);
        return {policy_(h), torch::tanh(value_(h)).squeeze(-1)};
    }

    ///
    /// \brief The device the network is on, without listing its parameters: the search asks at
    /// every position
    ///
    torch::Device device() const { return value_->weight.device(); }

  private:
    torch::nn::Sequential body_{nullptr};
    torch::nn::Linear policy_{nullptr};
    torch::nn::Linear value_{nullptr};
};

TORCH_MODULE(PolicyValueNet);

///
/// \brief Copy the weights of a network into another of the same shape
///
inline void copy_weights(PolicyValueNet &from, PolicyValueNet &to)
{
    torch::NoGradGuard no_grad;
    const auto source = from->parameters();
    auto target = to->parameters();
    for (std::size_t i = 0; i < source.size(); ++i)
    {
        target[i].copy_(source[i]);
    }
}

///
/// \brief Evaluates a position with a PolicyValueNet: the softmax of its logits over the legal
/// moves, 0 for the others, and its value. Satisfies game_evaluator
///
template <encodable_game Game> class NetworkEvaluator
{
  public:
    explicit NetworkEvaluator(PolicyValueNet net) : net_(std::move(net)) {}

    Evaluation evaluate(const Game &game)
    {
        torch::NoGradGuard no_grad;
        auto planes = game.encode();
        // the position goes to the network's device, and the logits come back to the CPU
        const auto x =
            torch::from_blob(planes.data(), {1, static_cast<int64_t>(planes.size())}, torch::kFloat)
                .to(net_->device());
        const auto [logits, value] = net_->forward(x);
        const auto l = logits.cpu().contiguous();
        const float *raw = l.template data_ptr<float>();

        Evaluation evaluation;
        evaluation.priors.assign(Game::n_moves(), 0.0);
        const auto moves = game.legal_moves();
        real_t most = -std::numeric_limits<real_t>::infinity();
        for (const auto move : moves)
        {
            most = std::max(most, static_cast<real_t>(raw[move]));
        }
        real_t sum = 0.0;
        for (const auto move : moves)
        {
            evaluation.priors[move] = std::exp(static_cast<real_t>(raw[move]) - most);
            sum += evaluation.priors[move];
        }
        for (const auto move : moves)
        {
            evaluation.priors[move] /= sum;
        }
        evaluation.value = static_cast<real_t>(value.template item<float>());
        return evaluation;
    }

    PolicyValueNet &network() noexcept { return net_; }

  private:
    PolicyValueNet net_;
};

///
/// \brief Plays the legal move to which an evaluator gives the highest prior, without any search:
/// the policy of the network alone
///
template <envs::board_games::two_player_game Game, game_evaluator<Game> Evaluator> class PriorPlayer
{
  public:
    explicit PriorPlayer(Evaluator &evaluator) : evaluator_(evaluator) {}

    uint_t select(const Game &game)
    {
        const auto priors = evaluator_.evaluate(game).priors;
        const auto moves = game.legal_moves();
        return *std::max_element(moves.begin(), moves.end(),
                                 [&priors](uint_t a, uint_t b) { return priors[a] < priors[b]; });
    }

  private:
    Evaluator &evaluator_;
};

///
/// \brief The settings of AlphaZero
///
struct AlphaZeroConfig
{
    /// The widths of the hidden layers of the network
    std::vector<uint_t> hidden{64, 64};

    /// The self-play games in a training iteration
    uint_t games_per_iteration{50};

    /// The simulations of the search for every move, in self-play and in the gate
    uint_t n_simulations{50};

    /// The weight of the exploration bonus of the search
    real_t c_puct{1.5};

    /// The Dirichlet noise at the root in self-play: its concentration and its share
    real_t dirichlet_alpha{1.0};
    real_t noise_fraction{0.25};

    /// The first moves of a game played at temperature 1, in proportion to the visits; the most
    /// visited move after them
    uint_t temperature_moves{2};

    /// The most positions kept for training, the most recent
    uint_t buffer_size{5000};

    /// The passes over the positions kept, the minibatch size, and Adam's step and L2 penalty, in
    /// every iteration
    uint_t epochs{4};
    uint_t batch_size{64};
    real_t learning_rate{1.0e-3};
    real_t weight_decay{1.0e-4};

    /// The games between the trained network and the best so far that decide whether it replaces
    /// it, half with each moving first, and the score (a win 1, a draw 1/2) it needs; 0 games: no
    /// gate, the trained network always generates the next games
    uint_t gate_games{0};
    real_t gate_threshold{0.55};

    uint_t seed{42};

    /// The device the networks train and evaluate positions on. The search itself, and the games,
    /// stay on the CPU: with one position at a time a GPU is slower, so leave it on the CPU unless
    /// the network is large
    torch::Device device{torch::kCPU};
};

///
/// \brief A position of a self-play game, with the targets of the network: the policy of the
/// search, from its visits at temperature 1, and the outcome of the game for the player to move
///
struct SelfPlaySample
{
    std::vector<float> state;
    std::vector<float> policy;
    float outcome{0.0f};
};

///
/// \brief What an iteration of AlphaZero did
///
struct AlphaZeroIteration
{
    uint_t games{0};
    uint_t positions{0};
    uint_t buffer{0};

    /// The mean outcome of the self-play games for the player who moved first
    real_t first_player_score{0.0};

    /// The mean losses of the last pass over the buffer
    real_t policy_loss{0.0};
    real_t value_loss{0.0};

    /// The score of the trained network against the best so far, -1 without a gate, and whether it
    /// replaced it
    real_t gate_score{-1.0};
    bool accepted{true};
};

///
/// \brief AlphaZero (Silver et al., 2017, 2018): a policy and value network, trained on games it
/// plays against itself with PUCTSearch
///
/// Every iteration, on_training_episode(start, iteration), plays games_per_iteration games from the
/// position start with the best network so far, adds their positions to a buffer of the most recent
/// ones, trains a candidate network for a few passes over the buffer with the loss
/// \f$(z - v)^2 - \pi^\top \log p\f$ and Adam's L2 penalty, and, with a gate, plays the candidate
/// against the best network and keeps whichever wins. It returns an EpisodeInfo, so that
/// \ref bitrl::rl::RLSerialAgentTrainer "RLSerialAgentTrainer" can run it with the game's start as
/// its environment.
///
template <encodable_game Game> class AlphaZero
{
  public:
    typedef NetworkEvaluator<Game> evaluator_type;

    explicit AlphaZero(const AlphaZeroConfig &config)
        : config_(config), best_(make_net()), candidate_(make_net()), best_evaluator_(best_),
          candidate_evaluator_(candidate_), generator_(config.seed)
    {
        if (config_.games_per_iteration == 0 || config_.batch_size == 0)
        {
            throw std::invalid_argument("AlphaZero: an iteration needs games and a batch");
        }
        copy_weights(candidate_, best_);
        // the evaluators share the networks, so they follow them to the device
        best_->to(config_.device);
        candidate_->to(config_.device);
        optimizer_ = std::make_unique<torch::optim::Adam>(
            candidate_->parameters(),
            torch::optim::AdamOptions(config_.learning_rate).weight_decay(config_.weight_decay));
    }

    ///
    /// \brief One iteration: self-play, training and the gate
    ///
    EpisodeInfo on_training_episode(const Game &start, uint_t iteration)
    {
        const auto begin = std::chrono::steady_clock::now();
        AlphaZeroIteration it;
        it.games = config_.games_per_iteration;
        real_t first_score = 0.0;
        for (uint_t g = 0; g < config_.games_per_iteration; ++g)
        {
            auto samples = self_play(start);
            it.positions += static_cast<uint_t>(samples.size());
            // the first sample is the first player's
            first_score += samples.empty() ? 0.0 : samples.front().outcome;
            for (auto &sample : samples)
            {
                buffer_.push_back(std::move(sample));
            }
        }
        while (buffer_.size() > config_.buffer_size)
        {
            buffer_.pop_front();
        }
        it.buffer = static_cast<uint_t>(buffer_.size());
        it.first_player_score = first_score / static_cast<real_t>(config_.games_per_iteration);

        train(it);

        if (config_.gate_games > 0)
        {
            it.gate_score = gate(start);
            it.accepted = it.gate_score >= config_.gate_threshold;
        }
        if (it.accepted)
        {
            copy_weights(candidate_, best_);
        }
        history_.push_back(it);

        EpisodeInfo info;
        info.episode_index = iteration;
        info.episode_iterations = it.positions;
        info.episode_reward = it.first_player_score;
        info.total_time = std::chrono::steady_clock::now() - begin;
        info.info["policy_loss"] = it.policy_loss;
        info.info["value_loss"] = it.value_loss;
        info.info["gate_score"] = it.gate_score;
        info.info["accepted"] = it.accepted;
        return info;
    }

    ///
    /// \brief Play a game from a position with the best network, and return its positions with
    /// their targets
    ///
    std::vector<SelfPlaySample> self_play(const Game &start)
    {
        PUCTSearch<Game, evaluator_type> search(search_config(true), best_evaluator_);
        std::vector<SelfPlaySample> samples;
        std::vector<uint_t> players;
        Game game = start;
        for (uint_t move_number = 0; !game.is_over(); ++move_number)
        {
            const auto result = search.search(game);
            const auto policy = visit_policy(result.visits, 1.0);
            SelfPlaySample sample;
            sample.state = game.encode();
            sample.policy.assign(policy.begin(), policy.end());
            samples.push_back(std::move(sample));
            players.push_back(game.player());
            const auto move = move_number < config_.temperature_moves
                                  ? sample_move(policy, generator_)
                                  : sample_move(visit_policy(result.visits, 0.0), generator_);
            game.play(move);
        }
        // outcome() is for the player who would move next
        for (std::size_t i = 0; i < samples.size(); ++i)
        {
            samples[i].outcome =
                static_cast<float>(players[i] == game.player() ? game.outcome() : -game.outcome());
        }
        return samples;
    }

    ///
    /// \brief The evaluator of the best network so far, the one to play with
    ///
    evaluator_type &evaluator() noexcept { return best_evaluator_; }

    ///
    /// \brief The best network so far
    ///
    PolicyValueNet &network() noexcept { return best_; }

    ///
    /// \brief What every iteration did
    ///
    const std::vector<AlphaZeroIteration> &history() const noexcept { return history_; }

    ///
    /// \brief The settings of the search for self-play (with noise) or for play (without)
    ///
    PUCTConfig search_config(bool noise)
    {
        PUCTConfig search;
        search.n_simulations = config_.n_simulations;
        search.c_puct = config_.c_puct;
        search.dirichlet_alpha = noise ? config_.dirichlet_alpha : 0.0;
        search.noise_fraction = config_.noise_fraction;
        search.seed = static_cast<uint_t>(generator_());
        return search;
    }

    const AlphaZeroConfig &config() const noexcept { return config_; }

  private:
    AlphaZeroConfig config_;
    PolicyValueNet best_;
    PolicyValueNet candidate_;
    evaluator_type best_evaluator_;
    evaluator_type candidate_evaluator_;
    std::unique_ptr<torch::optim::Adam> optimizer_;
    std::deque<SelfPlaySample> buffer_;
    std::mt19937 generator_;
    std::vector<AlphaZeroIteration> history_;

    // both networks start from the same seeded weights; the best is a copy of the candidate anyway
    PolicyValueNet make_net() const
    {
        torch::manual_seed(config_.seed);
        return PolicyValueNet(Game::encoded_size(), Game::n_moves(), config_.hidden);
    }

    void train(AlphaZeroIteration &it)
    {
        const auto n = static_cast<int64_t>(buffer_.size());
        const auto n_inputs = static_cast<int64_t>(Game::encoded_size());
        const auto n_moves = static_cast<int64_t>(Game::n_moves());
        auto states = torch::empty({n, n_inputs});
        auto policies = torch::empty({n, n_moves});
        auto outcomes = torch::empty({n});
        for (int64_t i = 0; i < n; ++i)
        {
            const auto &sample = buffer_[static_cast<std::size_t>(i)];
            states[i] = torch::from_blob(const_cast<float *>(sample.state.data()), {n_inputs},
                                         torch::kFloat);
            policies[i] = torch::from_blob(const_cast<float *>(sample.policy.data()), {n_moves},
                                           torch::kFloat);
            outcomes[i] = sample.outcome;
        }
        // filled on the CPU, then copied to the device in one go
        states = states.to(config_.device);
        policies = policies.to(config_.device);
        outcomes = outcomes.to(config_.device);

        std::vector<int64_t> order(static_cast<std::size_t>(n));
        std::iota(order.begin(), order.end(), 0);
        const auto batch = static_cast<int64_t>(config_.batch_size);
        for (uint_t epoch = 0; epoch < config_.epochs; ++epoch)
        {
            std::shuffle(order.begin(), order.end(), generator_);
            real_t policy_total = 0.0;
            real_t value_total = 0.0;
            int64_t batches = 0;
            for (int64_t first = 0; first < n; first += batch)
            {
                const auto last = std::min(first + batch, n);
                const auto index =
                    torch::from_blob(order.data() + first, {last - first}, torch::kLong)
                        .to(config_.device, /*non_blocking=*/false, /*copy=*/true);
                const auto [logits, values] = candidate_->forward(states.index_select(0, index));
                const auto policy_loss =
                    -(policies.index_select(0, index) * torch::log_softmax(logits, 1))
                         .sum(1)
                         .mean();
                const auto value_loss = torch::mse_loss(values, outcomes.index_select(0, index));
                optimizer_->zero_grad();
                (policy_loss + value_loss).backward();
                optimizer_->step();
                policy_total += policy_loss.item<float>();
                value_total += value_loss.item<float>();
                ++batches;
            }
            it.policy_loss = policy_total / static_cast<real_t>(std::max<int64_t>(batches, 1));
            it.value_loss = value_total / static_cast<real_t>(std::max<int64_t>(batches, 1));
        }
    }

    // the score of the candidate against the best network, the first temperature_moves moves of
    // every game at temperature 1 so that the games differ
    real_t gate(const Game &start)
    {
        PUCTSearch<Game, evaluator_type> candidate(search_config(false), candidate_evaluator_);
        PUCTSearch<Game, evaluator_type> best(search_config(false), best_evaluator_);
        real_t score = 0.0;
        for (uint_t g = 0; g < config_.gate_games; ++g)
        {
            const bool candidate_first = g % 2 == 0;
            Game game = start;
            for (uint_t move_number = 0; !game.is_over(); ++move_number)
            {
                const bool candidate_moves = (game.player() == start.player()) == candidate_first;
                const auto result = candidate_moves ? candidate.search(game) : best.search(game);
                const real_t temperature = move_number < config_.temperature_moves ? 1.0 : 0.0;
                game.play(sample_move(visit_policy(result.visits, temperature), generator_));
            }
            // outcome() is for the player to move, who did not make the last move
            const bool candidate_to_move = (game.player() == start.player()) == candidate_first;
            const real_t outcome = candidate_to_move ? game.outcome() : -game.outcome();
            score += 0.5 * (outcome + 1.0);
        }
        return score / static_cast<real_t>(config_.gate_games);
    }
};

} // namespace rl::games
} // namespace bitrl

#endif // BITRL_RL_GAMES_ALPHA_ZERO_H
