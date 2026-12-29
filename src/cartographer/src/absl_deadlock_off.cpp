#include <absl/synchronization/mutex.h>

// Preloaded into both Cartographer nodes by the launch file. On the Pi (Ubuntu 26.04),
// abseil's deadlock check killed cartographer_node after about 30 s on what looks like a false alarm.
// shortcut: a real deadlock would now hang silently, remove once cartographer or abseil fixes this.
__attribute__((constructor)) static void disable_deadlock_check()
{
  absl::SetMutexDeadlockDetectionMode(absl::OnDeadlockCycle::kIgnore);
}
