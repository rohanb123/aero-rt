// Persistent worker pool: threads are created once and parked on a condition variable
// between jobs. run(job) calls job(worker_index) on every worker and waits for all of
// them. Creating the pool is setup; running a job allocates nothing.
#pragma once

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "aero/core/platform.hpp"

namespace aero {

class ThreadPool {
 public:
  explicit ThreadPool(int n, bool pin = false) : n_(n < 1 ? 1 : n) {
    workers_.reserve(static_cast<std::size_t>(n_));
    for (int i = 0; i < n_; ++i)
      workers_.emplace_back([this, i, pin] {
        if (pin) platform::pin_current_thread(i);
        loop(i);
      });
  }
  ~ThreadPool() {
    {
      std::lock_guard<std::mutex> lk(m_);
      quit_ = true;
    }
    cv_.notify_all();
    for (auto& t : workers_) t.join();
  }
  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;

  int size() const noexcept { return n_; }

  void run(const std::function<void(int)>& job) {
    std::unique_lock<std::mutex> lk(m_);
    job_ = &job;
    remaining_ = n_;
    ++epoch_;
    cv_.notify_all();
    done_cv_.wait(lk, [this] { return remaining_ == 0; });
    job_ = nullptr;
  }

 private:
  void loop(int i) {
    std::uint64_t seen = 0;
    for (;;) {
      const std::function<void(int)>* job;
      {
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait(lk, [&] { return quit_ || epoch_ != seen; });
        if (quit_) return;
        seen = epoch_;
        job = job_;
      }
      (*job)(i);
      {
        std::lock_guard<std::mutex> lk(m_);
        if (--remaining_ == 0) done_cv_.notify_one();
      }
    }
  }

  int n_;
  std::vector<std::thread> workers_;
  std::mutex m_;
  std::condition_variable cv_, done_cv_;
  const std::function<void(int)>* job_ = nullptr;
  int remaining_ = 0;
  std::uint64_t epoch_ = 0;
  bool quit_ = false;
};

}  // namespace aero
