#include "bitrl/maths/optimization/linear_program.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace bitrl
{
namespace maths
{
namespace optim
{

namespace
{

// x_j = offset_j + sum of sign * y_k over the columns of y that make it up
struct Substitution
{
    real_t offset{0.0};
    Eigen::Index plus{-1};  // the y with sign +1, or -1 for none
    Eigen::Index minus{-1}; // the y with sign -1, or -1 for none
};

// The tableau of min d^T y s.t. B y <= h, y >= 0, with a slack a row and an artificial variable
// a row whose h is negative. Its last row holds the reduced costs, its last column the values.
class Tableau
{
  public:
    Tableau(const Eigen::MatrixXd &B, const Eigen::VectorXd &h,
            const LinearProgramSettings &settings)
        : settings_(settings), n_(B.cols()), m_(B.rows())
    {
        n_artificial_ = 0;
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            if (h[i] < 0.0)
            {
                ++n_artificial_;
            }
        }
        cols_ = n_ + m_ + n_artificial_;
        t_ = Eigen::MatrixXd::Zero(m_ + 1, cols_ + 1);
        basis_.assign(static_cast<std::size_t>(m_), 0);
        Eigen::Index art = n_ + m_;
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            const real_t sign = h[i] < 0.0 ? -1.0 : 1.0;
            t_.row(i).head(n_) = sign * B.row(i);
            t_(i, n_ + i) = sign;
            t_(i, cols_) = sign * h[i];
            if (h[i] < 0.0)
            {
                t_(i, art) = 1.0;
                basis_[i] = art++;
            }
            else
            {
                basis_[i] = n_ + i;
            }
        }
        start_ = t_.topRows(m_);
    }

    // phase 1: minimise the sum of the artificial variables; false when it stays positive
    bool phase_one(uint_t &iterations, bool &limit)
    {
        if (n_artificial_ == 0)
        {
            return true;
        }
        Eigen::VectorXd cost = Eigen::VectorXd::Zero(cols_);
        cost.tail(n_artificial_).setOnes();
        set_costs_(cost);
        const auto status = iterate_(cols_, iterations);
        limit = status == Status::LIMIT;
        if (limit)
        {
            return false;
        }
        if (-t_(m_, cols_) >
            settings_.tolerance * (1.0 + t_.col(cols_).head(m_).cwiseAbs().maxCoeff()))
        {
            return false;
        }
        // drive the artificial variables still in the basis, at zero, out of it
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            if (basis_[i] < n_ + m_)
            {
                continue;
            }
            for (Eigen::Index j = 0; j < n_ + m_; ++j)
            {
                if (std::abs(t_(i, j)) > settings_.pivot_tolerance)
                {
                    pivot_(i, j);
                    break;
                }
            }
            // a row with no such column is redundant; its artificial variable stays at zero
        }
        return true;
    }

    // phase 2: minimise d^T y, the artificial variables kept out of the basis
    LinearProgramStatus phase_two(const Eigen::VectorXd &d, uint_t &iterations)
    {
        Eigen::VectorXd cost = Eigen::VectorXd::Zero(cols_);
        cost.head(n_) = d;
        set_costs_(cost);
        switch (iterate_(n_ + m_, iterations))
        {
        case Status::OPTIMAL:
            return LinearProgramStatus::OPTIMAL;
        case Status::UNBOUNDED:
            return LinearProgramStatus::UNBOUNDED;
        default:
            return LinearProgramStatus::ITERATION_LIMIT;
        }
    }

    Eigen::VectorXd solution() const
    {
        Eigen::VectorXd y = Eigen::VectorXd::Zero(n_);
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            if (basis_[i] < n_)
            {
                y[basis_[i]] = t_(i, cols_);
            }
        }
        return y;
    }

  private:
    enum class Status
    {
        OPTIMAL,
        UNBOUNDED,
        LIMIT
    };

    // the reduced costs of `cost` given the basis, and minus the objective in the corner
    void set_costs_(const Eigen::VectorXd &cost)
    {
        cost_ = cost;
        t_.row(m_).head(cols_) = cost.transpose();
        t_(m_, cols_) = 0.0;
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            const real_t cb = cost[basis_[i]];
            if (cb != 0.0)
            {
                t_.row(m_) -= cb * t_.row(i);
            }
        }
    }

    // pivot until optimal, unbounded or out of iterations; only the first `can_enter` columns
    // may enter the basis
    Status iterate_(Eigen::Index can_enter, uint_t &iterations)
    {
        uint_t degenerate = 0;
        while (true)
        {
            const bool bland = degenerate >= settings_.degenerate_pivots;
            Eigen::Index enter = -1;
            real_t best = -settings_.tolerance;
            for (Eigen::Index j = 0; j < can_enter; ++j)
            {
                const real_t r = t_(m_, j);
                if (r < best)
                {
                    enter = j;
                    if (bland)
                    {
                        break;
                    }
                    best = r;
                }
            }
            if (enter < 0)
            {
                return Status::OPTIMAL;
            }
            if (iterations >= settings_.max_iterations)
            {
                return Status::LIMIT;
            }

            // the ratio test. Normally in two passes (Harris): the largest step that breaks no
            // bound by more than the tolerance, then, of the rows that allow it, the one with the
            // largest pivot, which keeps the tableau stable. In Bland's mode the smallest ratio,
            // ties going to the smallest index in the basis, which cannot cycle
            real_t limit = std::numeric_limits<real_t>::infinity();
            for (Eigen::Index i = 0; i < m_; ++i)
            {
                const real_t a = t_(i, enter);
                if (a > settings_.pivot_tolerance)
                {
                    const real_t slack = bland ? 0.0 : settings_.tolerance;
                    limit = std::min(limit, (std::max(t_(i, cols_), 0.0) + slack) / a);
                }
            }
            if (limit == std::numeric_limits<real_t>::infinity())
            {
                return Status::UNBOUNDED;
            }
            Eigen::Index leave = -1;
            for (Eigen::Index i = 0; i < m_; ++i)
            {
                const real_t a = t_(i, enter);
                if (a <= settings_.pivot_tolerance)
                {
                    continue;
                }
                const real_t q = std::max(t_(i, cols_), 0.0) / a;
                const bool allowed = bland ? q <= limit + settings_.tolerance : q <= limit;
                if (allowed &&
                    (leave < 0 || (bland ? basis_[i] < basis_[leave] : a > t_(leave, enter))))
                {
                    leave = i;
                }
            }
            const real_t ratio = std::max(t_(leave, cols_), 0.0) / t_(leave, enter);
            degenerate = ratio <= settings_.tolerance ? degenerate + 1 : 0;
            pivot_(leave, enter);
            ++iterations;
            if (settings_.refactor_every > 0 && iterations % settings_.refactor_every == 0)
            {
                refactor_();
            }
        }
    }

    // the tableau computed again from the starting one and the basis, which removes the rounding
    // errors the pivots have piled up
    void refactor_()
    {
        Eigen::MatrixXd basis(m_, m_);
        for (Eigen::Index i = 0; i < m_; ++i)
        {
            basis.col(i) = start_.col(basis_[i]);
        }
        t_.topRows(m_) = basis.partialPivLu().solve(start_);
        set_costs_(cost_);
    }

    void pivot_(Eigen::Index row, Eigen::Index col)
    {
        // a value the tolerance let go slightly negative is a zero
        t_(row, cols_) = std::max(t_(row, cols_), 0.0);
        t_.row(row) /= t_(row, col);
        // one rank-one update, which runs down the columns of the column-major tableau
        Eigen::VectorXd factors = t_.col(col);
        factors[row] = 0.0;
        const Eigen::RowVectorXd pivot_row = t_.row(row);
        t_.noalias() -= factors * pivot_row;
        basis_[row] = col;
    }

    LinearProgramSettings settings_;
    Eigen::Index n_;
    Eigen::Index m_;
    Eigen::Index n_artificial_{0};
    Eigen::Index cols_{0};
    Eigen::MatrixXd t_;
    Eigen::MatrixXd start_;
    Eigen::VectorXd cost_;
    std::vector<Eigen::Index> basis_;
};

} // namespace

LinearProgramResult solve_linear_program(const Eigen::VectorXd &c, const Eigen::MatrixXd &A,
                                         const Eigen::VectorXd &b, const Eigen::VectorXd &lower,
                                         const Eigen::VectorXd &upper,
                                         const LinearProgramSettings &settings)
{
    const auto n = c.size();
    if (A.cols() != n || A.rows() != b.size() || lower.size() != n || upper.size() != n)
    {
        throw std::invalid_argument("solve_linear_program: the sizes do not match");
    }
    for (Eigen::Index j = 0; j < n; ++j)
    {
        if (lower[j] > upper[j])
        {
            throw std::invalid_argument(
                "solve_linear_program: a lower bound exceeds its upper one");
        }
    }

    // y >= 0: x = l + y with a row y <= u - l when both are finite, x = u - y when only u is,
    // and x = y+ - y- when neither is
    std::vector<Substitution> subs(static_cast<std::size_t>(n));
    Eigen::Index n_y = 0;
    std::vector<Eigen::Index> bounded;
    for (Eigen::Index j = 0; j < n; ++j)
    {
        auto &s = subs[j];
        const bool has_lower = std::isfinite(lower[j]);
        const bool has_upper = std::isfinite(upper[j]);
        if (has_lower)
        {
            s.offset = lower[j];
            s.plus = n_y++;
            if (has_upper)
            {
                bounded.push_back(j);
            }
        }
        else if (has_upper)
        {
            s.offset = upper[j];
            s.minus = n_y++;
        }
        else
        {
            s.plus = n_y++;
            s.minus = n_y++;
        }
    }

    const Eigen::Index m = A.rows() + static_cast<Eigen::Index>(bounded.size());
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(m, n_y);
    Eigen::VectorXd h(m);
    Eigen::VectorXd d = Eigen::VectorXd::Zero(n_y);
    Eigen::VectorXd offsets(n);
    for (Eigen::Index j = 0; j < n; ++j)
    {
        offsets[j] = subs[j].offset;
        if (subs[j].plus >= 0)
        {
            B.col(subs[j].plus).head(A.rows()) += A.col(j);
            d[subs[j].plus] += c[j];
        }
        if (subs[j].minus >= 0)
        {
            B.col(subs[j].minus).head(A.rows()) -= A.col(j);
            d[subs[j].minus] -= c[j];
        }
    }
    h.head(A.rows()) = b - A * offsets;
    for (std::size_t k = 0; k < bounded.size(); ++k)
    {
        const auto j = bounded[k];
        const auto row = A.rows() + static_cast<Eigen::Index>(k);
        B(row, subs[j].plus) = 1.0;
        h[row] = upper[j] - lower[j];
    }

    // every row scaled to a largest coefficient of 1, so that one tolerance suits them all
    for (Eigen::Index i = 0; i < m; ++i)
    {
        const real_t largest = B.row(i).cwiseAbs().maxCoeff();
        if (largest > 0.0)
        {
            B.row(i) /= largest;
            h[i] /= largest;
        }
    }

    LinearProgramResult result;
    Tableau tableau(B, h, settings);
    bool limit = false;
    if (!tableau.phase_one(result.iterations, limit))
    {
        result.status =
            limit ? LinearProgramStatus::ITERATION_LIMIT : LinearProgramStatus::INFEASIBLE;
        return result;
    }
    result.status = tableau.phase_two(d, result.iterations);
    if (result.status != LinearProgramStatus::OPTIMAL)
    {
        return result;
    }
    const Eigen::VectorXd y = tableau.solution();
    result.x = offsets;
    for (Eigen::Index j = 0; j < n; ++j)
    {
        if (subs[j].plus >= 0)
        {
            result.x[j] += y[subs[j].plus];
        }
        if (subs[j].minus >= 0)
        {
            result.x[j] -= y[subs[j].minus];
        }
    }
    result.objective = c.dot(result.x);
    return result;
}

} // namespace optim
} // namespace maths
} // namespace bitrl
