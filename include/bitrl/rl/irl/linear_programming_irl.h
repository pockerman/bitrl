#ifndef BITRL_RL_IRL_LINEAR_PROGRAMMING_IRL_H
#define BITRL_RL_IRL_LINEAR_PROGRAMMING_IRL_H

#include "bitrl/base/bitrl_types.h"

#include "bitrl/maths/optimization/linear_program.h"

#include <Eigen/Dense>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace bitrl
{
namespace rl::irl
{

///
/// \brief The settings of LinearProgrammingIRL
///
struct LinearProgrammingIRLConfig
{
    /// The discount of the expert's problem
    real_t gamma{0.95};

    /// The weight \f$\lambda\f$ of the L1 penalty, which prefers rewards that are zero in most
    /// states, or weights that are zero for most features. 0 for none
    real_t l1{0.0};

    /// The bound on every reward, \f$|R(s)| \le R_{\max}\f$, or on every weight; it fixes the scale
    real_t r_max{1.0};

    /// With features only: how much a violated constraint costs per unit, against a satisfied one
    /// earning its margin. A reward made of features may not make the expert optimal everywhere,
    /// so Ng and Russell (2000) replace the constraints with the penalty
    /// \f$p(x) = \min(x, c\,x)\f$, \f$c = 2\f$
    real_t violation_weight{2.0};

    /// The settings of the simplex method that solves the program
    maths::optim::LinearProgramSettings solver;
};

///
/// \brief What LinearProgrammingIRL::fit() found
///
struct LinearProgrammingIRLResult
{
    /// The reward of entering each state
    DynVec<real_t> rewards;

    /// With features: the weights, `rewards = features * weights`; empty without
    DynVec<real_t> weights;

    /// The summed margin, \f$\sum_s \min_{a \ne a_1(s)} [Q(s, a_1(s)) - Q(s, a)]\f$, or with
    /// features the summed penalty \f$\sum_s \min_a p(\cdot)\f$
    real_t margin{0.0};

    /// The objective, the margin minus \f$\lambda\f$ times the L1 norm
    real_t objective{0.0};

    /// How the simplex method ended; the rest is set only when it is OPTIMAL
    maths::optim::LinearProgramStatus status{maths::optim::LinearProgramStatus::ITERATION_LIMIT};

    /// The pivots of the simplex method
    uint_t iterations{0};
};

/**
 * @class LinearProgrammingIRL
 * @brief Inverse RL by linear programming (Ng and Russell, Algorithms for inverse reinforcement
 * learning, ICML 2000): among the rewards for which the expert's policy is optimal, the one under
 * which it beats the next best action by the widest margin, summed over the states, with an L1
 * penalty:
 * \f[
 * \max_{R}\; \sum_{s} \min_{a \ne a_1(s)} \bigl[ Q_R(s, a_1(s)) - Q_R(s, a) \bigr]
 * - \lambda \lVert R \rVert_1
 * \quad\text{s.t.}\quad
 * Q_R(s, a_1(s)) \ge Q_R(s, a),\; |R(s)| \le R_{\max} .
 * \f]
 *
 * It needs the dynamics and the expert's whole policy, an action \f$a_1(s)\f$ for every state, not
 * demonstrations. The rewards are those of entering a state, as everywhere in bitrl's IRL, and
 * the action values of the expert's policy are linear in them: \f$Q_R(s, a) = A_a(s)\, R\f$, with
 * \f[
 * A_a = P_a + \gamma \tilde P_a (I - \gamma \tilde P_{a_1})^{-1} P_{a_1},
 * \f]
 * where \f$P_a\f$ holds the probabilities of the next states under action \f$a\f$, and
 * \f$\tilde P_a\f$ the same without the outcomes that end the episode, whose value is not carried
 * on. For the Ng and Russell form, with a reward of the current state, that is
 * \f$(P_{a_1} - P_a)(I - \gamma P_{a_1})^{-1} R \succeq 0\f$. The constraints are on the states
 * where the episode goes on; a terminal state, which has no outcomes, has no choice to explain.
 *
 * With features, the reward is \f$R = \Phi w\f$, the variables are the weights, bounded by
 * \f$R_{\max}\f$, and a reward of the features may not make the expert optimal everywhere: the
 * constraints give way to the penalty \f$p(x) = \min(x, c\,x)\f$ of each margin, as in section 4
 * of the paper.
 *
 * The program is solved exactly, to a vertex, by the simplex method of solve_linear_program(),
 * so a reward the penalty makes zero is exactly zero. Its tableau has about \f$3|S|\f$ columns
 * and \f$|S|(2|A| + 1)\f$ rows, so it suits grids of a few hundred states.
 */
class LinearProgrammingIRL
{
  public:
    ///
    /// \brief Throws std::invalid_argument for a gamma outside [0, 1), a negative l1, an r_max
    /// that is not positive or a violation_weight below 1
    ///
    explicit LinearProgrammingIRL(const LinearProgrammingIRLConfig &config = {});

    const LinearProgrammingIRLConfig &config() const noexcept { return config_; }

    ///
    /// \brief The matrices \f$A_a\f$, one an action, for which \f$Q_R(s, a) = A_a(s)\, R\f$ when
    /// the expert takes `expert_actions[s]` in every state and the reward of entering a state is
    /// \f$R\f$. The environment gives its dynamics with `p(s, a)`, a list of (probability, next
    /// state, reward, done). Throws std::invalid_argument when there is not an action a state, or
    /// one is out of range.
    ///
    template <typename Env>
    static std::vector<DynMat<real_t>>
    action_value_matrices(const Env &env, const std::vector<uint_t> &expert_actions, real_t gamma);

    ///
    /// \brief The reward of every state that explains the expert's actions, `expert_actions[s]` in
    /// state `s`. Throws as action_value_matrices().
    ///
    template <typename Env>
    LinearProgrammingIRLResult fit(const Env &env, const std::vector<uint_t> &expert_actions) const;

    ///
    /// \brief The same with a reward made of features, `features` a row a state, a column a
    /// feature. Throws std::invalid_argument also when `features` has not a row a state.
    ///
    template <typename Env>
    LinearProgrammingIRLResult fit(const Env &env, const std::vector<uint_t> &expert_actions,
                                   const DynMat<real_t> &features) const;

  private:
    LinearProgrammingIRLConfig config_;

    // the rows m = A_{a_1(s)}(s) - A_a(s), a state and an action other than the expert's, and the
    // state each belongs to, over the states where the episode goes on
    template <typename Env>
    static void margins_(const Env &env, const std::vector<uint_t> &expert_actions, real_t gamma,
                         DynMat<real_t> &rows, std::vector<uint_t> &state_of_row,
                         std::vector<uint_t> &constrained);

    LinearProgrammingIRLResult solve_(const DynMat<real_t> &margins,
                                      const std::vector<uint_t> &state_of_row, uint_t n_constrained,
                                      uint_t n_variables, bool hard) const;
};

inline LinearProgrammingIRL::LinearProgrammingIRL(const LinearProgrammingIRLConfig &config)
    : config_(config)
{
    if (!(config_.gamma >= 0.0 && config_.gamma < 1.0))
    {
        throw std::invalid_argument("LinearProgrammingIRL: gamma must be in [0, 1)");
    }
    if (!(config_.l1 >= 0.0))
    {
        throw std::invalid_argument("LinearProgrammingIRL: l1 must not be negative");
    }
    if (!(config_.r_max > 0.0))
    {
        throw std::invalid_argument("LinearProgrammingIRL: r_max must be positive");
    }
    if (!(config_.violation_weight >= 1.0))
    {
        throw std::invalid_argument("LinearProgrammingIRL: violation_weight must be at least 1");
    }
}

template <typename Env>
std::vector<DynMat<real_t>>
LinearProgrammingIRL::action_value_matrices(const Env &env,
                                            const std::vector<uint_t> &expert_actions, real_t gamma)
{
    const auto n_states = env.n_states();
    const auto n_actions = env.n_actions();
    if (expert_actions.size() != n_states)
    {
        throw std::invalid_argument("LinearProgrammingIRL: expected an action a state");
    }
    for (const auto a : expert_actions)
    {
        if (a >= n_actions)
        {
            throw std::invalid_argument("LinearProgrammingIRL: an action out of range");
        }
    }

    // the next states of every action, with and without the outcomes that end the episode
    std::vector<DynMat<real_t>> p(n_actions, DynMat<real_t>::Zero(n_states, n_states));
    std::vector<DynMat<real_t>> p_on(n_actions, DynMat<real_t>::Zero(n_states, n_states));
    for (uint_t s = 0; s < n_states; ++s)
    {
        for (uint_t a = 0; a < n_actions; ++a)
        {
            for (const auto &outcome : env.p(s, a))
            {
                const auto prob = std::get<0>(outcome);
                const auto next = std::get<1>(outcome);
                p[a](s, next) += prob;
                if (!std::get<3>(outcome))
                {
                    p_on[a](s, next) += prob;
                }
            }
        }
    }

    // the same for the expert's policy
    DynMat<real_t> p_expert(n_states, n_states);
    DynMat<real_t> p_expert_on(n_states, n_states);
    for (uint_t s = 0; s < n_states; ++s)
    {
        p_expert.row(s) = p[expert_actions[s]].row(s);
        p_expert_on.row(s) = p_on[expert_actions[s]].row(s);
    }

    // the values of the expert's policy, V = (I - gamma P~)^{-1} P R, as a matrix times R
    const DynMat<real_t> identity = DynMat<real_t>::Identity(n_states, n_states);
    const DynMat<real_t> values = (identity - gamma * p_expert_on).partialPivLu().solve(p_expert);

    std::vector<DynMat<real_t>> result;
    result.reserve(n_actions);
    for (uint_t a = 0; a < n_actions; ++a)
    {
        result.push_back(p[a] + gamma * p_on[a] * values);
    }
    return result;
}

template <typename Env>
void LinearProgrammingIRL::margins_(const Env &env, const std::vector<uint_t> &expert_actions,
                                    real_t gamma, DynMat<real_t> &rows,
                                    std::vector<uint_t> &state_of_row,
                                    std::vector<uint_t> &constrained)
{
    const auto q = action_value_matrices(env, expert_actions, gamma);
    const auto n_states = env.n_states();
    const auto n_actions = env.n_actions();

    // a state where no action has an outcome ends the episode, and has nothing to explain
    constrained.clear();
    for (uint_t s = 0; s < n_states; ++s)
    {
        bool terminal = true;
        for (uint_t a = 0; a < n_actions && terminal; ++a)
        {
            terminal = env.p(s, a).empty();
        }
        if (!terminal)
        {
            constrained.push_back(s);
        }
    }

    const auto n_rows = constrained.size() * (n_actions - 1);
    rows.resize(static_cast<Eigen::Index>(n_rows), n_states);
    state_of_row.assign(n_rows, 0);
    uint_t r = 0;
    for (uint_t i = 0; i < constrained.size(); ++i)
    {
        const auto s = constrained[i];
        const auto best = expert_actions[s];
        for (uint_t a = 0; a < n_actions; ++a)
        {
            if (a == best)
            {
                continue;
            }
            rows.row(r) = q[best].row(s) - q[a].row(s);
            state_of_row[r] = i;
            ++r;
        }
    }
}

template <typename Env>
LinearProgrammingIRLResult
LinearProgrammingIRL::fit(const Env &env, const std::vector<uint_t> &expert_actions) const
{
    DynMat<real_t> rows;
    std::vector<uint_t> state_of_row;
    std::vector<uint_t> constrained;
    margins_(env, expert_actions, config_.gamma, rows, state_of_row, constrained);
    auto result = solve_(rows, state_of_row, constrained.size(), env.n_states(), true);
    return result;
}

template <typename Env>
LinearProgrammingIRLResult LinearProgrammingIRL::fit(const Env &env,
                                                     const std::vector<uint_t> &expert_actions,
                                                     const DynMat<real_t> &features) const
{
    if (static_cast<uint_t>(features.rows()) != env.n_states())
    {
        throw std::invalid_argument("LinearProgrammingIRL: expected features a state");
    }
    DynMat<real_t> rows;
    std::vector<uint_t> state_of_row;
    std::vector<uint_t> constrained;
    margins_(env, expert_actions, config_.gamma, rows, state_of_row, constrained);

    // the margins are linear in the weights through the features
    const DynMat<real_t> feature_rows = rows * features;
    auto result = solve_(feature_rows, state_of_row, constrained.size(),
                         static_cast<uint_t>(features.cols()), false);
    if (result.status == maths::optim::LinearProgramStatus::OPTIMAL)
    {
        result.weights = result.rewards;
        result.rewards = (features * result.weights.transpose()).transpose();
    }
    return result;
}

inline LinearProgrammingIRLResult
LinearProgrammingIRL::solve_(const DynMat<real_t> &margins, const std::vector<uint_t> &state_of_row,
                             uint_t n_constrained, uint_t n_variables, bool hard) const
{
    // the variables: the rewards (or weights) x, a margin t a constrained state, and u >= |x|
    const auto n = static_cast<Eigen::Index>(n_variables);
    const auto n_t = static_cast<Eigen::Index>(n_constrained);
    const Eigen::Index n_all = 2 * n + n_t;
    const auto t_at = [n](Eigen::Index i) { return n + i; };
    const auto u_at = [n, n_t](Eigen::Index i) { return n + n_t + i; };

    // two rows a margin, and two a reward for its absolute value
    const Eigen::Index n_rows = 2 * margins.rows() + 2 * n;
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n_rows, n_all);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(n_rows);
    Eigen::Index row = 0;
    for (Eigen::Index m = 0; m < margins.rows(); ++m)
    {
        const auto t = t_at(static_cast<Eigen::Index>(state_of_row[m]));
        // t_s <= margin
        A(row, t) = 1.0;
        A.row(row).head(n) = -margins.row(m);
        ++row;
        if (hard)
        {
            // margin >= 0
            A.row(row).head(n) = -margins.row(m);
        }
        else
        {
            // t_s <= c margin, so that t_s is at most p(margin)
            A(row, t) = 1.0;
            A.row(row).head(n) = -config_.violation_weight * margins.row(m);
        }
        ++row;
    }
    for (Eigen::Index j = 0; j < n; ++j)
    {
        // x <= u and -x <= u
        A(row, j) = 1.0;
        A(row, u_at(j)) = -1.0;
        ++row;
        A(row, j) = -1.0;
        A(row, u_at(j)) = -1.0;
        ++row;
    }

    // minimise -sum t + l1 sum u, with |x| <= r_max, t free and u >= 0
    const real_t inf = std::numeric_limits<real_t>::infinity();
    Eigen::VectorXd c = Eigen::VectorXd::Zero(n_all);
    Eigen::VectorXd lower(n_all);
    Eigen::VectorXd upper(n_all);
    lower.head(n).setConstant(-config_.r_max);
    upper.head(n).setConstant(config_.r_max);
    c.segment(n, n_t).setConstant(-1.0);
    lower.segment(n, n_t).setConstant(-inf);
    upper.segment(n, n_t).setConstant(inf);
    c.tail(n).setConstant(config_.l1);
    lower.tail(n).setZero();
    upper.tail(n).setConstant(inf);

    const auto lp = maths::optim::solve_linear_program(c, A, b, lower, upper, config_.solver);

    LinearProgrammingIRLResult result;
    result.status = lp.status;
    result.iterations = lp.iterations;
    if (lp.status != maths::optim::LinearProgramStatus::OPTIMAL)
    {
        return result;
    }
    const Eigen::VectorXd x = lp.x.head(n);
    result.rewards = x.transpose();
    // the margin of each state at the solution
    const Eigen::VectorXd at = margins * x;
    std::vector<real_t> smallest(n_constrained, inf);
    for (Eigen::Index m = 0; m < margins.rows(); ++m)
    {
        const real_t value = hard ? at[m] : std::min(at[m], config_.violation_weight * at[m]);
        auto &s = smallest[state_of_row[m]];
        s = std::min(s, value);
    }
    result.margin = 0.0;
    for (const auto s : smallest)
    {
        result.margin += s == inf ? 0.0 : s;
    }
    result.objective = result.margin - config_.l1 * x.cwiseAbs().sum();
    return result;
}

} // namespace rl::irl
} // namespace bitrl

#endif // BITRL_RL_IRL_LINEAR_PROGRAMMING_IRL_H
