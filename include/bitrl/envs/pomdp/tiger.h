#ifndef BITRL_ENVS_POMDP_TIGER_H
#define BITRL_ENVS_POMDP_TIGER_H

#include "bitrl/base/bitrl_types.h"
#include "bitrl/envs/pomdp/discrete_pomdp_env.h"

#include <any>
#include <string>
#include <unordered_map>

namespace bitrl
{
namespace envs::pomdp
{

///
/// \brief The tiger problem of Kaelbling, Littman and Cassandra, "Planning and acting in
/// partially observable stochastic domains", Artificial Intelligence 101, 1998.
///
/// There are two doors. Behind one is a tiger, behind the other a treasure, and the agent does
/// not know which. It can open a door or listen. Listening costs 1 and the agent hears the tiger
/// behind the door it is behind with probability `listen_accuracy`, 0.85, and behind the other
/// one otherwise. Opening the door of the treasure gives 10 and opening the door of the tiger
/// costs 100. Either way the tiger is put behind a door at random again, and the agent goes on.
///
/// - states: TIGER_LEFT, TIGER_RIGHT
/// - actions: LISTEN, OPEN_LEFT, OPEN_RIGHT
/// - observations: HEAR_LEFT and HEAR_RIGHT after listening, NOTHING at the start and after a
///   door is opened, which says nothing about where the tiger is
///
/// The problem goes on forever, with the discount 0.95, so an episode is cut short after
/// `max_steps`, 100 by default.
///
/// make() options: `listen_accuracy` (real_t, in [0.5, 1]), `discount` (real_t) and
/// `max_steps` (uint_t).
///
class Tiger final : public DiscretePOMDPEnv<3, 3>
{
  public:
    typedef DiscretePOMDPEnv<3, 3> base_type;

    static const std::string name;

    // states
    static constexpr uint_t TIGER_LEFT = 0;
    static constexpr uint_t TIGER_RIGHT = 1;

    // actions
    static constexpr uint_t LISTEN = 0;
    static constexpr uint_t OPEN_LEFT = 1;
    static constexpr uint_t OPEN_RIGHT = 2;

    // observations
    static constexpr uint_t HEAR_LEFT = 0;
    static constexpr uint_t HEAR_RIGHT = 1;
    static constexpr uint_t NOTHING = 2;

    // rewards
    static constexpr real_t LISTEN_REWARD = -1.0;
    static constexpr real_t TREASURE_REWARD = 10.0;
    static constexpr real_t TIGER_REWARD = -100.0;

    Tiger();

    void make(const std::string &version,
              const std::unordered_map<std::string, std::any> &make_options,
              const std::unordered_map<std::string, std::any> &reset_options) override;

    ///
    /// \brief The probability of hearing the tiger behind the door it is behind
    ///
    real_t listen_accuracy() const noexcept { return listen_accuracy_; }

  private:
    real_t listen_accuracy_{0.85};
};

} // namespace envs::pomdp
} // namespace bitrl

#endif // BITRL_ENVS_POMDP_TIGER_H
