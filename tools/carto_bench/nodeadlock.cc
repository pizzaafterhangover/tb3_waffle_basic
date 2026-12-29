// Ubuntu's libabsl tracks lock order, but NDEBUG code never reports destroyed mutexes to it. Reused addresses then
// look like a deadlock and Cartographer aborts. Turn the tracking off.
#include "absl/synchronization/mutex.h"
__attribute__((constructor)) static void off() {
  absl::SetMutexDeadlockDetectionMode(absl::OnDeadlockCycle::kIgnore);
}
