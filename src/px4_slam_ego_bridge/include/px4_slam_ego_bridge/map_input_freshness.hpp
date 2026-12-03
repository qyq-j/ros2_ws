#pragma once

#include <chrono>
#include <string>

namespace px4_slam_ego_bridge
{
using InputClock = std::chrono::steady_clock;

inline bool inputFresh(bool received, InputClock::time_point receipt,
                       double timeout, InputClock::time_point now = InputClock::now())
{
  const double age = std::chrono::duration<double>(now - receipt).count();
  return received && timeout > 0.0 && age >= 0.0 && age <= timeout;
}

// A static historical map remains useful while current sensing is alive. Its
// repeated publication alone is never evidence that current inputs are healthy.
inline bool mapSourceReady(const std::string & mode, bool odom_fresh,
                           bool have_history, bool history_fresh, bool live_fresh)
{
  if (!odom_fresh) return false;
  if (mode == "live_only") return live_fresh;
  if (mode == "history_only") return have_history && (history_fresh || live_fresh);
  return live_fresh || (have_history && history_fresh);
}
}  // namespace px4_slam_ego_bridge
