/// @file scope_exit.hpp
/// @brief Minimal RAII guard that runs a callable when it goes out of scope.

#pragma once
#include <utility>

/// Runs the stored callable in its destructor. Not copyable or movable.
template <typename F>
class ScopeExit {
  public:
    explicit ScopeExit(F f) : f_(std::move(f)) {}
    ~ScopeExit() { f_(); }
    ScopeExit(const ScopeExit&) = delete;
    ScopeExit& operator=(const ScopeExit&) = delete;

  private:
    F f_;
};

/// Create a ScopeExit guard. Example: `auto guard = scope_exit([this] { callParamCallbacks(); });`
template <typename F>
ScopeExit<F> scope_exit(F f) {
    return ScopeExit<F>(std::move(f));
}
