#include "bitrl/envs/pomdp/tiger.h"

#include <stdexcept>
#include <utility>

namespace bitrl
{
namespace envs::pomdp
{

const std::string Tiger::name = "Tiger";

Tiger::Tiger() : base_type(name) {}

void Tiger::make(const std::string &version,
                 const std::unordered_map<std::string, std::any> &make_options,
                 const std::unordered_map<std::string, std::any> &reset_options)
{
    const auto accuracy = option_<real_t>(make_options, "listen_accuracy", 0.85);
    if (!(accuracy >= 0.5 && accuracy <= 1.0))
    {
        throw std::invalid_argument("Tiger: listen_accuracy must be in [0.5, 1]");
    }
    const auto discount = option_<real_t>(make_options, "discount", 0.95);

    DiscretePOMDPModel model(2, 3, 3, discount);
    model.set_initial_belief({0.5, 0.5});
    for (uint_t s = 0; s < 2; ++s)
    {
        model.set_initial_observation(s, NOTHING, 1.0);

        // listening leaves the tiger where it is
        model.set_transition(s, LISTEN, s, 1.0);
        model.set_reward(s, LISTEN, LISTEN_REWARD);
        model.set_observation(LISTEN, s, s == TIGER_LEFT ? HEAR_LEFT : HEAR_RIGHT, accuracy);
        model.set_observation(LISTEN, s, s == TIGER_LEFT ? HEAR_RIGHT : HEAR_LEFT,
                              1.0 - accuracy);

        // opening a door puts the tiger behind a door at random
        for (const uint_t open : {OPEN_LEFT, OPEN_RIGHT})
        {
            const bool tiger = (open == OPEN_LEFT) == (s == TIGER_LEFT);
            model.set_reward(s, open, tiger ? TIGER_REWARD : TREASURE_REWARD);
            for (uint_t s_next = 0; s_next < 2; ++s_next)
            {
                model.set_transition(s, open, s_next, 0.5);
                model.set_observation(open, s_next, NOTHING, 1.0);
            }
        }
    }
    make_(version, make_options, reset_options, std::move(model), 100);
    listen_accuracy_ = accuracy;
}

} // namespace envs::pomdp
} // namespace bitrl
