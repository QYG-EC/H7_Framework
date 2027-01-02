#pragma once

#include "BlackBox.hpp"
#include "event_queue.h"
#include <atomic>

namespace BlackBox
{
inline std::atomic_flag access{}; // 读出期间拒绝恢复记录
inline EventQueue<Frame, 64> queue;
inline std::atomic<State> state{State::Scanning};
static_assert(std::atomic<State>::is_always_lock_free);
} // namespace BlackBox
