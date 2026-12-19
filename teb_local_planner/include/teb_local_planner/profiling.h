// Stage timers for benchmark builds (cmake -DTEB_PROFILING=ON, see benchmark/README.md).
// Without TEB_PROFILING the macro expands to nothing.
#ifndef TEB_LOCAL_PLANNER_PROFILING_H_
#define TEB_LOCAL_PLANNER_PROFILING_H_

#ifdef TEB_PROFILING

#include <chrono>
#include <cstdint>
#include <map>
#include <string>

namespace teb_local_planner
{
namespace profiling
{

struct Stage
{
  std::int64_t total_ns{0};
  std::int64_t calls{0};
};

//! Accumulated time per stage name (single-threaded use: the control loop)
inline std::map<std::string, Stage>& stages()
{
  static std::map<std::string, Stage> instance;
  return instance;
}

class ScopedTimer
{
public:
  explicit ScopedTimer(const char* name) : name_(name), start_(std::chrono::steady_clock::now()) {}
  ~ScopedTimer()
  {
    Stage& stage = stages()[name_];
    stage.total_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - start_).count();
    ++stage.calls;
  }

private:
  const char* name_;
  std::chrono::steady_clock::time_point start_;
};

}  // namespace profiling
}  // namespace teb_local_planner

#define TEB_PROFILE_CONCAT_(a, b) a##b
#define TEB_PROFILE_CONCAT(a, b) TEB_PROFILE_CONCAT_(a, b)
#define TEB_PROFILE_SCOPE(name) ::teb_local_planner::profiling::ScopedTimer TEB_PROFILE_CONCAT(teb_profile_scope_, __LINE__)(name)

#else

#define TEB_PROFILE_SCOPE(name)

#endif  // TEB_PROFILING

#endif  // TEB_LOCAL_PLANNER_PROFILING_H_
