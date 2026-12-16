#ifndef BITRL_MATHS_OPTIMIZATION_LINEAR_PROGRAM_H
#define BITRL_MATHS_OPTIMIZATION_LINEAR_PROGRAM_H

#include "bitrl/base/bitrl_types.h"

#include <Eigen/Dense>

namespace bitrl
{
namespace maths
{
namespace optim
{

///
/// \brief How solve_linear_program() ended
///
enum class LinearProgramStatus
{
    OPTIMAL,        ///< an optimal solution was found
    INFEASIBLE,     ///< no point meets the constraints
    UNBOUNDED,      ///< the objective decreases without bound
    ITERATION_LIMIT ///< stopped at max_iterations pivots
};

///
/// \brief The settings of solve_linear_program()
///
struct LinearProgramSettings
{
    /// Pivots at most, over both phases
    uint_t max_iterations{100000};

    /// A reduced cost, a value or a phase 1 objective below this counts as zero, and a bound may
    /// be broken by this much in the ratio test
    real_t tolerance{1.0e-9};

    /// The smallest pivot: a coefficient of the entering column below it is taken as zero
    real_t pivot_tolerance{1.0e-7};

    /// Pivots in a row that do not improve the objective before the entering variable is chosen
    /// by Bland's rule, the smallest index, which cannot cycle, rather than by the most negative
    /// reduced cost
    uint_t degenerate_pivots{50};

    /// Pivots between two computations of the tableau from scratch, from its basis, which clear
    /// the rounding errors of the pivots; 0 for never
    uint_t refactor_every{100};
};

///
/// \brief What solve_linear_program() found
///
struct LinearProgramResult
{
    LinearProgramStatus status{LinearProgramStatus::ITERATION_LIMIT};

    /// The solution, when the status is OPTIMAL
    Eigen::VectorXd x;

    /// The objective at the solution, \f$c^T x\f$
    real_t objective{0.0};

    /// The pivots, over both phases
    uint_t iterations{0};
};

///
/// \brief Solve the linear program
/// \f[
/// \min_x c^T x \quad \text{subject to} \quad A x \le b, \quad l \le x \le u,
/// \f]
/// where a bound may be infinite, by the simplex method on a dense tableau, in two phases: the
/// first finds a vertex that meets the constraints, the second the best vertex. The entering
/// variable has the most negative reduced cost, and after `degenerate_pivots` pivots in a row that
/// do not improve the objective, the smallest index (Bland's rule), so that the method cannot
/// cycle.
///
/// Every pivot costs the size of the tableau, the rows of A and the finite upper bounds by the
/// columns and twice the rows, so it suits a few hundred constraints, or a few thousand at most.
/// Throws std::invalid_argument when the sizes do not match or a lower bound exceeds its upper
/// one.
///
LinearProgramResult solve_linear_program(const Eigen::VectorXd &c, const Eigen::MatrixXd &A,
                                         const Eigen::VectorXd &b, const Eigen::VectorXd &lower,
                                         const Eigen::VectorXd &upper,
                                         const LinearProgramSettings &settings = {});

} // namespace optim
} // namespace maths
} // namespace bitrl

#endif // BITRL_MATHS_OPTIMIZATION_LINEAR_PROGRAM_H
