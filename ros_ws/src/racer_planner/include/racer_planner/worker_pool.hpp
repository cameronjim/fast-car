// WorkerPool (PLAN_PNP2 P3): a fixed set of threads that split one index range per call, for the
// MPPI rollouts. The workers are created once and sleep on a condition variable between calls (no
// spinning: a spinning SCHED_FIFO thread runs into the RT throttle), the caller does a share of
// the work itself, and run() returns when every share is done. Shares are fixed contiguous ranges
// (share i of n is [n*i/T, n*(i+1)/T)), so which thread computes an index never changes what is
// computed. run() never allocates; it must be called from one thread at a time.
// Threads are created by the constructor and inherit the creating thread's scheduling policy and
// CPU mask (the planner process runs under SCHED_FIFO 40 from config/scheduling.yaml).
#ifndef RACER_PLANNER_WORKER_POOL_HPP_
#define RACER_PLANNER_WORKER_POOL_HPP_

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace racer_planner {

class WorkerPool {
 public:
  //: The most threads (caller included) a pool runs; the Orin Nano has 6 cores.
  static constexpr int kMaxThreads = 8;

  // threads: how many threads share each call, the caller included, clamped to [1, kMaxThreads];
  // 1 starts no thread and run() is a plain loop.
  explicit WorkerPool(int threads);
  ~WorkerPool();
  WorkerPool(const WorkerPool&) = delete;
  WorkerPool& operator=(const WorkerPool&) = delete;

  int threads() const { return threads_; }

  // Calls fn(begin, end) once per share of [0, n), shares in parallel, and returns when all are
  // done. F is any callable taking (int, int); it must not throw.
  template <class F>
  void run(int n, F& fn) {
    run_raw(n, &thunk<F>, &fn);
  }

  // Share i of `threads` over [0, n): [n*i/threads, n*(i+1)/threads).
  static int share_begin(int n, int i, int threads) {
    return static_cast<int>(static_cast<std::int64_t>(n) * i / threads);
  }

 private:
  using Fn = void (*)(void*, int, int);
  template <class F>
  static void thunk(void* f, int b, int e) {
    (*static_cast<F*>(f))(b, e);
  }
  void run_raw(int n, Fn fn, void* ctx);
  void worker(int index);

  int threads_;
  std::vector<std::thread> workers_;
  std::mutex m_;
  std::condition_variable start_cv_;
  std::condition_variable done_cv_;
  std::uint64_t generation_ = 0;  // bumped by every run()
  int remaining_ = 0;             // worker shares not finished in this generation
  bool stop_ = false;
  Fn fn_ = nullptr;
  void* ctx_ = nullptr;
  int n_ = 0;
};

}  // namespace racer_planner

#endif  // RACER_PLANNER_WORKER_POOL_HPP_
