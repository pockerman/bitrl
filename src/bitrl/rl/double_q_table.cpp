#include "bitrl/rl/double_q_table.h"

namespace bitrl::rl
{

void with_double_q_table_mixin<DynMat<real_t>>::with_double_q_table_mixin::initialize(
    const std::vector<index_type> &indices, action_type n_actions, real_t init_value)
{

    q_table_1.resize(indices.size(), n_actions);
    q_table_2.resize(indices.size(), n_actions);

    for (uint_t s = 0; s < indices.size(); ++s)
    {
        for (uint_t a = 0; a < n_actions; ++a)
        {

            q_table_1(s, a) = init_value;
            q_table_2(s, a) = init_value;
        }
    }
}

} // namespace bitrl::rl
