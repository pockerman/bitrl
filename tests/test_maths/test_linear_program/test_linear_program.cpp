#include "bitrl/maths/optimization/linear_program.h"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace
{

using bitrl::maths::optim::LinearProgramSettings;
using bitrl::maths::optim::LinearProgramStatus;
using bitrl::maths::optim::solve_linear_program;

const double INF = std::numeric_limits<double>::infinity();

Eigen::VectorXd vec(std::initializer_list<double> values)
{
    Eigen::VectorXd v(static_cast<Eigen::Index>(values.size()));
    Eigen::Index i = 0;
    for (const auto x : values)
    {
        v[i++] = x;
    }
    return v;
}

} // namespace

// max 3x + 5y s.t. x <= 4, 2y <= 12, 3x + 2y <= 18, x, y >= 0: the optimum is (2, 6)
TEST(TestLinearProgram, TextbookMaximum)
{
    Eigen::MatrixXd A(3, 2);
    A << 1, 0, 0, 2, 3, 2;
    const auto r =
        solve_linear_program(vec({-3, -5}), A, vec({4, 12, 18}), vec({0, 0}), vec({INF, INF}));
    ASSERT_EQ(r.status, LinearProgramStatus::OPTIMAL);
    EXPECT_NEAR(r.x[0], 2.0, 1.0e-9);
    EXPECT_NEAR(r.x[1], 6.0, 1.0e-9);
    EXPECT_NEAR(r.objective, -36.0, 1.0e-9);
}

// x + y >= 2 needs the first phase, as the origin breaks it
TEST(TestLinearProgram, FirstPhase)
{
    Eigen::MatrixXd A(1, 2);
    A << -1, -1;
    const auto r = solve_linear_program(vec({1, 2}), A, vec({-2}), vec({0, 0}), vec({INF, INF}));
    ASSERT_EQ(r.status, LinearProgramStatus::OPTIMAL);
    EXPECT_NEAR(r.x[0], 2.0, 1.0e-9);
    EXPECT_NEAR(r.x[1], 0.0, 1.0e-9);
    EXPECT_NEAR(r.objective, 2.0, 1.0e-9);
}

// a free variable bounded by a row, one with only an upper bound, and one with both bounds
TEST(TestLinearProgram, Bounds)
{
    Eigen::MatrixXd A(1, 3);
    A << -1, 0, 0;
    const auto r =
        solve_linear_program(vec({1, -1, 1}), A, vec({3}), vec({-INF, -INF, -2}), vec({INF, 5, 7}));
    ASSERT_EQ(r.status, LinearProgramStatus::OPTIMAL);
    EXPECT_NEAR(r.x[0], -3.0, 1.0e-9);
    EXPECT_NEAR(r.x[1], 5.0, 1.0e-9);
    EXPECT_NEAR(r.x[2], -2.0, 1.0e-9);
    EXPECT_NEAR(r.objective, -10.0, 1.0e-9);
}

TEST(TestLinearProgram, Infeasible)
{
    Eigen::MatrixXd A(2, 1);
    A << 1, -1;
    const auto r = solve_linear_program(vec({1}), A, vec({1, -2}), vec({0}), vec({INF}));
    EXPECT_EQ(r.status, LinearProgramStatus::INFEASIBLE);
}

TEST(TestLinearProgram, Unbounded)
{
    Eigen::MatrixXd A(1, 2);
    A << 1, -1;
    const auto r = solve_linear_program(vec({-1, 0}), A, vec({1}), vec({0, 0}), vec({INF, INF}));
    EXPECT_EQ(r.status, LinearProgramStatus::UNBOUNDED);
}

// Beale's example, on which the rule of the most negative reduced cost cycles for ever without
// a guard against it; the optimum is -1/20 at x1 = 1/25, x3 = 1
TEST(TestLinearProgram, BealeDoesNotCycle)
{
    Eigen::MatrixXd A(3, 4);
    A << 0.25, -60, -1.0 / 25.0, 9, //
        0.5, -90, -1.0 / 50.0, 3,   //
        0, 0, 1, 0;
    LinearProgramSettings settings;
    settings.degenerate_pivots = 5;
    settings.max_iterations = 1000;
    const auto r = solve_linear_program(vec({-0.75, 150, -1.0 / 50.0, 6}), A, vec({0, 0, 1}),
                                        vec({0, 0, 0, 0}), vec({INF, INF, INF, INF}), settings);
    ASSERT_EQ(r.status, LinearProgramStatus::OPTIMAL);
    EXPECT_NEAR(r.objective, -0.05, 1.0e-9);
    EXPECT_NEAR(r.x[0], 0.04, 1.0e-9);
    EXPECT_NEAR(r.x[2], 1.0, 1.0e-9);
}

TEST(TestLinearProgram, Throws)
{
    Eigen::MatrixXd A(1, 2);
    A << 1, 1;
    EXPECT_THROW(solve_linear_program(vec({1}), A, vec({1}), vec({0, 0}), vec({1, 1})),
                 std::invalid_argument);
    EXPECT_THROW(solve_linear_program(vec({1, 1}), A, vec({1, 2}), vec({0, 0}), vec({1, 1})),
                 std::invalid_argument);
    EXPECT_THROW(solve_linear_program(vec({1, 1}), A, vec({1}), vec({0, 2}), vec({1, 1})),
                 std::invalid_argument);
}
