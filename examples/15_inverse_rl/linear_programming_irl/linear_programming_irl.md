\page bitrl_example_linear_programming_irl Linear programming IRL: the reward under which the expert wins by the widest margin

The first algorithm for inverse RL (Ng and Russell, 2000) needs more than demonstrations: the
dynamics and the expert's whole policy, an action for every cell. Of all the rewards under which
that policy is optimal, it takes the one under which the expert's action beats the next best by
the widest margin, summed over the cells, with an L1 penalty that prefers simple rewards. That is a
linear program. This example solves it on the grid of \ref bitrl_example_expert_demonstrations,
with a reward a cell and with a reward made of the grid's four features, and takes the second to
the grid of \ref bitrl_example_max_entropy_irl that the expert never saw.

![On the grid the expert never saw, the best policy of the reward linear programming recovered from the features takes the same road to the goal as the best policy of the true reward.](linear_programming_irl.gif)

## What you need

Nothing beyond bitrl. The method is
\ref bitrl::rl::irl::LinearProgrammingIRL "LinearProgrammingIRL", which solves its program with
\ref bitrl::maths::optim::solve_linear_program "solve_linear_program", the simplex method. The
<a href="https://pockerman.github.io/bitsim_bitrl_docs/bitrl_inverse_rl_guide.html">inverse RL guide</a> writes the program out.

## The program

The reward is that of entering a cell, as everywhere in bitrl's IRL. For a fixed policy the action
values are linear in it,
\f$Q_R(s, a) = A_a(s)\, R\f$, with
\f$A_a = P_a + \gamma \tilde P_a (I - \gamma \tilde P_{a_1})^{-1} P_{a_1}\f$, where \f$a_1\f$ is the
expert's policy and \f$\tilde P\f$ leaves out the moves that end the episode. So "the expert's
action is the best" is a set of linear constraints on \f$R\f$, and the program is

\f[
\max_{R}\; \sum_{s} \min_{a \ne a_1(s)} \bigl[ Q_R(s, a_1(s)) - Q_R(s, a) \bigr]
- \lambda \lVert R \rVert_1
\quad\text{s.t.}\quad
Q_R(s, a_1(s)) \ge Q_R(s, a),\; |R(s)| \le 1 ,
\f]

over the 79 cells where the episode goes on. With features, \f$R = \Phi w\f$, the variables are the
four weights, and since four weights may not make the expert optimal everywhere, the constraints
become a penalty: a margin \f$x\f$ counts \f$\min(x, 2x)\f$, so a violated one costs twice what a
satisfied one earns.

The expert is the one of the other examples, the best policy of the true reward on a grid where a
step slips one time in ten. The tables count a cell as *explained* by a reward when the expert's
action there is the only best one under it, and score a reward by the expected value difference
(EVD) of its best policy: how much of the true reward that policy loses against the expert's.

## What it found

**With no penalty** the program finds a reward that is \f$-1\f$, the bound, in most of the grass
and water and in some of the road, small elsewhere, and \f$+1\f$ at the goal. The expert's action
is the best in every cell, as the constraints require, but the only best in just 60 of the 79. The
objective sums the *smallest* margin of each cell, and the program trades some cells' margins down
to zero to raise others. In those 19 cells value iteration breaks the tie its own way, and the best
policy of this reward loses 1.93 of the true reward: more than the 1.06 of a reward that is 1 at the
goal and 0 elsewhere. Explaining the expert is not the same as leading to it.

**The penalty** thins the reward out. Up to \f$\lambda = 0.2\f$ little changes; by
\f$\lambda = 1\f$ only 47 cells have a reward, the margin has fallen from 37.7 to 3.5, and the
reward's best policy loses nothing. From \f$\lambda = 1.208\f$ the reward is zero everywhere. Ng
and Russell take \f$\lambda\f$ just below that point; at \f$0.9\f$ times the last value with a
reward, 1.087, it has 45 nonzero cells: the goal at \f$+1\f$, costs of at most 0.14, most of them
on grass and water, a few small bonuses on the road near the goal, and nothing on most of the road. It explains 66 cells and loses 0.022. It is simpler than
the true reward, which charges every cell, and nearly as good on this grid. In between, the EVD
does not fall steadily: at 0.5 it is 0.51, at 0.75 it is 1.89, as the ties come and go. Past the
point where the reward is zero, the best policy is whatever value iteration's tie-breaking makes of
the simplex method's rounding errors, so its EVD means nothing.

**With features**, the program gives the weights \f$(-0.25, -1, -1, +1)\f$ for road, grass, water
and goal, each divided by the largest, against the true \f$(-0.05, -0.3, -1, +1)\f$. Grass and
water cost the same, as in maximum-entropy IRL, because the expert never chooses between them. Four
weights cannot make the expert's action the only best everywhere, and they do in 70 cells, but
their best policy loses only 0.016 on the expert's grid and 0.015 on the new one, where the
maximum-entropy reward of 50 demonstrations loses 0.075 and 1.24. The comparison is not fair to
maximum-entropy IRL: the program sees the expert's action in every cell, including the many no
demonstration visits, and the exact dynamics, where maximum-entropy IRL has 50 sampled episodes.

## Solving it

The program with a reward a cell has 239 variables and 634 constraints. bitsim's quadratic
programming solver, QPSolver, solves it as a program without a quadratic term, but ADMM, its
method, reaches a high accuracy on a linear program only slowly: without the penalty, after 200000
iterations and 8.7 s, it had still not met a tolerance of \f$10^{-7}\f$, and its rewards were up to
0.006 from the optimum's, too far to tell which rewards are zero, the point of the penalty. So bitrl has its own simplex method,
\ref bitrl::maths::optim::solve_linear_program "solve_linear_program", which ends at a vertex,
where a reward the penalty removes is zero up to rounding errors of about \f$10^{-8}\f$. Its dense
tableau suits a few hundred constraints; here it takes about 1300 pivots and 0.8 s a program, and
193 pivots with features. Its objectives agree with those of the HiGHS solver, in SciPy, to seven
digits.

## Running the example

@code{.sh}
./linear_programming_irl [--bisections 12] [--quick 0]
python examples/tools/feature_grid_gif.py feature_grid_new_grid.txt \
    --demonstrations expert_new_grid.csv --title "the true reward" \
    --demonstrations lp_new_grid.csv --title "linear programming, features" \
    --episodes 1,0 --out linear_programming_irl.gif
@endcode

It takes about 40 seconds, some 25 programs with a reward a cell; `--bisections` sets how finely it
looks for the penalty at which the reward is zero. `--quick 1` skips the penalty, parts 2 and 3,
and solves only two programs, as the smoke test does.

## Output

@code
1. The rewards that explain the expert's policy, a reward a cell, |R| <= 1, no penalty
   the simplex method: 1294 pivots, 0.9 s; summed margin 37.7037 over the 79 cells where the episode goes on
    -0.91 -0.08 -0.13 -0.12 -0.90 -0.02 -1.00 -1.00 -1.00 -1.00      S.....gggg
    -0.17 -1.00 -0.91 -1.00 -1.00 -0.08 -1.00 -1.00 -1.00 -1.00      .gggg.gggg
    -0.17 -1.00 -1.00 -1.00 -1.00 -0.81 -0.04 +0.09 +0.08 -0.01      .gwwg.....
    -0.12 -0.17 -1.00 -1.00 -1.00 -0.08 -1.00 -1.00 -1.00 -0.02      .gwwg.www.
    -1.00 -1.00 -0.96 -1.00 -1.00 +0.04 -1.00 -1.00 -1.00 -0.01      .gggg.www.
    -1.00 -0.87 -0.08 -0.06 -0.25 -0.90 -1.00 +0.07 -1.00 -1.00      ......ggg.
    -0.21 -1.00 -1.00 -1.00 -1.00 -1.00 -1.00 -0.23 -0.95 +0.11      ggggwwwg..
    -0.96 -0.91 -0.90 -0.03 -0.08 -0.07 -0.92 -0.23 -1.00 +1.00      S..g....gG
   the true reward, for comparison
    -0.05 -0.05 -0.05 -0.05 -0.05 -0.05 -0.30 -0.30 -0.30 -0.30      S.....gggg
    -0.05 -0.30 -0.30 -0.30 -0.30 -0.05 -0.30 -0.30 -0.30 -0.30      .gggg.gggg
    -0.05 -0.30 -1.00 -1.00 -0.30 -0.05 -0.05 -0.05 -0.05 -0.05      .gwwg.....
    -0.05 -0.30 -1.00 -1.00 -0.30 -0.05 -1.00 -1.00 -1.00 -0.05      .gwwg.www.
    -0.05 -0.30 -0.30 -0.30 -0.30 -0.05 -1.00 -1.00 -1.00 -0.05      .gggg.www.
    -0.05 -0.05 -0.05 -0.05 -0.05 -0.05 -0.30 -0.30 -0.30 -0.05      ......ggg.
    -0.30 -0.30 -0.30 -0.30 -1.00 -1.00 -1.00 -0.30 -0.05 -0.05      ggggwwwg..
    -0.05 -0.05 -0.05 -0.30 -0.05 -0.05 -0.05 -0.05 -0.30 +1.00      S..g....gG

2. The L1 penalty
     lambda    nonzero       margin      explained          EVD
       0.00         80      37.7037         60/79       1.9278
       0.05         79      37.7023         62/79       1.9278
       0.20         79      37.4410         59/79       1.8862
       0.50         67      34.2032         65/79       0.5124
       0.75         65      27.2657         65/79       1.8949
       1.00         47       3.4771         70/79       0.0000
       1.25          0       0.0000          0/79       0.8313
       1.50          0      -0.0000         18/79       0.8513
       2.00          0      -0.0000          7/79       2.6310

   the reward at lambda = 1
        0     0     0     0     0     0     0 -0.04 -0.04 -0.04      S.....gggg
    +0.01 -0.02     0 -0.08 -0.08     0 -0.02 -0.01 -0.01 -0.01      .gggg.gggg
    +0.03 -0.00 -0.01 -0.13 -0.08 +0.08     0 +0.04 +0.05 +0.03      .gwwg.....
    +0.00     0     0 -0.07 -0.08 +0.00 -0.03 -0.00 -0.08     0      .gwwg.www.
        0 -0.02 -0.00 -0.07 -0.08     0 -0.01 -0.07 -0.01     0      .gggg.www.
    -0.01     0     0     0     0     0 -0.06     0 -0.18     0      ......ggg.
        0 -0.02 -0.01 -0.01 -0.01 -0.01 -0.15     0     0     0      ggggwwwg..
        0     0     0     0     0     0 -0.10 -0.00 -0.06 +1.00      S..g....gG

   the reward is zero everywhere from lambda = 1.2080 (between 1.2078 and 1.2080)
   just below it, at lambda = 1.0870: 45 nonzero rewards, margin 3.1851, 66/79 cells explained, EVD 0.0224
        0     0     0     0     0     0     0 -0.01 -0.01 -0.01      S.....gggg
    +0.02 -0.01     0 -0.07 -0.08     0 -0.02 -0.01     0 -0.01      .gggg.gggg
    +0.03 -0.00     0 -0.13 -0.08 +0.09     0 +0.05 +0.03 +0.04      .gwwg.....
    +0.00     0     0 -0.07 -0.07     0 -0.01 -0.00 -0.05     0      .gwwg.www.
        0 -0.02 -0.00 -0.07 -0.08 +0.01 -0.01 -0.04 -0.00     0      .gggg.www.
    -0.01     0     0     0     0     0 -0.03     0 -0.14     0      ......ggg.
        0 -0.03 -0.01 -0.01 -0.01 -0.01 -0.13     0     0     0      ggggwwwg..
        0     0     0     0     0     0 -0.08 -0.00 -0.06 +1.00      S..g....gG

3. What the rewards explain, on the expert's grid
                                     explained          EVD
   the true reward                      79/79       0.0000
   no penalty                           60/79       1.9278
   just below the zero reward           66/79       0.0224
   only the goal                        51/79       1.0550

4. A reward made of the four features, |w| <= 1
   the simplex method: 193 pivots, 0.04 s; summed penalised margin 24.8357
                                  road  grass  water   goal
   the true weights              -0.05  -0.30  -1.00  +1.00
   linear programming            -0.25  -1.00  -1.00  +1.00
   (each divided by its largest)
                                     explained          EVD EVD, new grid
   the true reward                      79/79       0.0000       0.0000
   linear programming                   70/79       0.0158       0.0154

   wrote expert_new_grid.csv, lp_new_grid.csv and feature_grid_new_grid.txt
@endcode

## The code

\include linear_programming_irl/linear_programming_irl.cpp
