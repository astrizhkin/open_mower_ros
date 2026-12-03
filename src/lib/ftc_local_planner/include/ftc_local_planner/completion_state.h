#ifndef FTC_LOCAL_PLANNER__COMPLETION_STATE_H_
#define FTC_LOCAL_PLANNER__COMPLETION_STATE_H_

// Shared completion state between the FTC controller plugin and the FTC goal-checker plugin.
//
// WHY THIS EXISTS. nav2_core::Controller has no isGoalReached(); nav2 moved goal completion into a
// separate nav2_core::GoalChecker plugin (research §13.5, plan §11.1). FTC's completion predicate is
// `current_state == FINISHED && !is_crashed` — a property of the controller's state machine, not of a
// pose difference — so the stock SimpleGoalChecker cannot express it and the checker has to observe the
// controller. controller_server (nav2 1.3.14) hands the goal checker only the node and the costmap,
// never the controller, so the two plugins need a same-process route. Both are loaded by the same
// controller_server process from the same library, so a process-local registry keyed by the controller's
// plugin name is the smallest thing that works. It is deliberately NOT a topic: the checker is consulted
// synchronously in the control loop and must not race a DDS delivery.
//
// Fail-closed: if the checker cannot resolve the controller, it reports "not reached". A checker that
// guesses "reached" would end a mowing pass early; a checker that says "not reached" leaves the action
// running, which is visible.

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ftc_local_planner
{

/// The FTC planner state machine. Same five states, same order, as the ROS 1 FTCPlanner.
enum PlannerState : std::uint32_t
{
  PRE_ROTATE = 0,
  FOLLOWING = 1,
  WAITING_FOR_GOAL_APPROACH = 2,
  POST_ROTATE = 3,
  FINISHED = 4
};

/// What the controller publishes about itself, and what the goal checker reads.
struct CompletionState
{
  std::uint32_t state{PRE_ROTATE};
  bool crashed{false};
  std::uint32_t current_index{0};   // index into the path last handed to setPlan
  std::uint32_t plan_size{0};
};

/// Process-local registry of completion states, keyed by the controller's plugin name.
class CompletionRegistry
{
public:
  /// Create (or replace) the state a controller advertises under `name`.
  static std::shared_ptr<CompletionState> acquire(const std::string & name);

  /// Drop the state a controller advertised under `name`.
  static void release(const std::string & name);

  /// Resolve a state. Returns nullptr when no controller of that name is live in this process.
  static std::shared_ptr<CompletionState> find(const std::string & name);

  /// Names currently registered — used when the checker is configured without a controller name.
  static std::vector<std::string> names();

private:
  static std::mutex & mutex();
  static std::unordered_map<std::string, std::weak_ptr<CompletionState>> & states();
};

}  // namespace ftc_local_planner

#endif  // FTC_LOCAL_PLANNER__COMPLETION_STATE_H_
