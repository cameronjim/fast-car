#include "racer_planner/worker_pool.hpp"

#include <algorithm>

namespace racer_planner {

WorkerPool::WorkerPool(int threads) : threads_(std::min(std::max(threads, 1), kMaxThreads)) {
  workers_.reserve(static_cast<std::size_t>(threads_ - 1));
  for (int i = 1; i < threads_; ++i) workers_.emplace_back([this, i] { worker(i); });
}

WorkerPool::~WorkerPool() {
  {
    std::lock_guard<std::mutex> lock(m_);
    stop_ = true;
  }
  start_cv_.notify_all();
  for (auto& t : workers_) t.join();
}

void WorkerPool::run_raw(int n, Fn fn, void* ctx) {
  if (n <= 0) return;
  if (threads_ == 1) {
    fn(ctx, 0, n);
    return;
  }
  {
    std::lock_guard<std::mutex> lock(m_);
    fn_ = fn;
    ctx_ = ctx;
    n_ = n;
    remaining_ = threads_ - 1;
    ++generation_;
  }
  start_cv_.notify_all();
  fn(ctx, 0, share_begin(n, 1, threads_));  // the caller's share
  std::unique_lock<std::mutex> lock(m_);
  done_cv_.wait(lock, [this] { return remaining_ == 0; });
}

void WorkerPool::worker(int index) {
  std::uint64_t seen = 0;
  for (;;) {
    Fn fn;
    void* ctx;
    int n;
    {
      std::unique_lock<std::mutex> lock(m_);
      start_cv_.wait(lock, [&] { return stop_ || generation_ != seen; });
      if (stop_) return;
      seen = generation_;
      fn = fn_;
      ctx = ctx_;
      n = n_;
    }
    const int b = share_begin(n, index, threads_);
    const int e = share_begin(n, index + 1, threads_);
    if (e > b) fn(ctx, b, e);
    bool last;
    {
      std::lock_guard<std::mutex> lock(m_);
      last = --remaining_ == 0;
    }
    if (last) done_cv_.notify_one();
  }
}

}  // namespace racer_planner
