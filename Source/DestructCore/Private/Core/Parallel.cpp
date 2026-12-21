// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Core/Parallel.h"

#include <algorithm>

#if defined(DC_UNREAL) && DC_UNREAL

#include "Async/ParallelFor.h"
#include "HAL/PlatformMisc.h"

namespace dc {

void parallelFor(std::size_t n, std::size_t grain, const std::function<void(std::size_t, std::size_t)>& fn) {
    if (n == 0) return;
    grain = std::max<std::size_t>(grain, 1);
    const std::size_t chunks = (n + grain - 1) / grain;
    if (chunks == 1) {  // (no task to hand out)
        fn(0, n);
        return;
    }
    ParallelFor(static_cast<int32>(chunks), [&](int32 c) {
        const std::size_t b = static_cast<std::size_t>(c) * grain;
        fn(b, std::min(n, b + grain));
    });
}

void setThreadCount(unsigned) {}
unsigned threadCount() { return static_cast<unsigned>(FPlatformMisc::NumberOfWorkerThreadsToSpawn() + 1); }

}  // namespace dc

#else

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#define DC_CPU_RELAX() _mm_pause()
#else
#define DC_CPU_RELAX() std::this_thread::yield()
#endif

namespace dc {

namespace {

// A fixed pool of workers running one job at a time: chunks are claimed from an atomic counter by the
// workers and the calling thread alike. A solver step takes well under a millisecond, and waking sleeping
// threads costs tens of microseconds, so idle workers spin for a short while before they sleep.
class Pool {
public:
    ~Pool() { resize(0); }

    void resize(unsigned workers) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_.store(true, std::memory_order_relaxed);
            gen_.fetch_add(1, std::memory_order_release);
        }
        wake_.notify_all();
        for (std::thread& t : threads_) t.join();
        threads_.clear();
        quit_.store(false, std::memory_order_relaxed);
        const std::uint64_t start = gen_.load(std::memory_order_relaxed);
        for (unsigned i = 0; i < workers; ++i) threads_.emplace_back([this, start] { workerLoop(start); });
    }

    unsigned workers() const { return static_cast<unsigned>(threads_.size()); }

    void run(std::size_t chunks, const std::function<void(std::size_t)>& chunkFn) {
        job_ = &chunkFn;
        chunks_ = chunks;
        next_.store(0, std::memory_order_relaxed);
        busy_.store(static_cast<int>(threads_.size()), std::memory_order_relaxed);
        {
            // Under the mutex, so a worker that is just going to sleep either sees the new job or is
            // counted in sleepers_ and gets the notification.
            std::lock_guard<std::mutex> lock(mutex_);
            gen_.fetch_add(1, std::memory_order_release);
        }
        if (sleepers_.load(std::memory_order_relaxed) > 0) wake_.notify_all();
        drain();
        while (busy_.load(std::memory_order_acquire) > 0) DC_CPU_RELAX();
        job_ = nullptr;
    }

private:
    static constexpr auto kSpin = std::chrono::microseconds(200);

    void drain() {
        for (;;) {
            const std::size_t c = next_.fetch_add(1, std::memory_order_relaxed);
            if (c >= chunks_) break;
            (*job_)(c);
        }
    }

    void workerLoop(std::uint64_t seen) {
        for (;;) {
            std::uint64_t g = gen_.load(std::memory_order_acquire);
            if (g == seen) {
                const auto until = std::chrono::steady_clock::now() + kSpin;
                for (int k = 0; (g = gen_.load(std::memory_order_acquire)) == seen; ++k) {
                    DC_CPU_RELAX();
                    if ((k & 63) == 0 && std::chrono::steady_clock::now() > until) break;
                }
            }
            if (g == seen) {
                std::unique_lock<std::mutex> lock(mutex_);
                sleepers_.fetch_add(1, std::memory_order_relaxed);
                wake_.wait(lock, [&] { return gen_.load(std::memory_order_acquire) != seen; });
                sleepers_.fetch_sub(1, std::memory_order_relaxed);
                g = gen_.load(std::memory_order_acquire);
            }
            seen = g;
            if (quit_.load(std::memory_order_relaxed)) return;
            drain();
            busy_.fetch_sub(1, std::memory_order_release);
        }
    }

    std::vector<std::thread> threads_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::atomic<std::uint64_t> gen_{0};
    std::atomic<int> sleepers_{0};
    std::atomic<bool> quit_{false};
    const std::function<void(std::size_t)>* job_ = nullptr;
    std::size_t chunks_ = 0;
    std::atomic<std::size_t> next_{0};
    std::atomic<int> busy_{0};
};

Pool& pool() {
    static Pool p;
    static bool started = [] {
        // DC_THREADS sets the thread count (tests, benchmarks). Default: two thirds of the hardware
        // threads. Measured on a 24-core Core Ultra 9 285K: 16 threads is fastest, and all 24 is slower
        // than one, because a worker the OS preempts for the desktop holds up the whole step.
        const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
        unsigned n = hw > 3 ? hw - hw / 3 : hw;
        if (const char* env = std::getenv("DC_THREADS")) n = std::max(1, std::atoi(env));
        p.resize(n - 1);
        return true;
    }();
    (void)started;
    return p;
}

std::mutex gRunMutex;  // one parallelFor at a time

}  // namespace

void parallelFor(std::size_t n, std::size_t grain, const std::function<void(std::size_t, std::size_t)>& fn) {
    if (n == 0) return;
    grain = std::max<std::size_t>(grain, 1);
    const std::size_t chunks = (n + grain - 1) / grain;
    Pool& p = pool();
    if (chunks == 1 || p.workers() == 0) {
        fn(0, n);
        return;
    }
    std::lock_guard<std::mutex> lock(gRunMutex);
    const std::function<void(std::size_t)> chunkFn = [&](std::size_t c) {
        const std::size_t b = c * grain;
        fn(b, std::min(n, b + grain));
    };
    p.run(chunks, chunkFn);
}

void setThreadCount(unsigned n) {
    std::lock_guard<std::mutex> lock(gRunMutex);
    pool().resize(std::max(1u, n) - 1);
}

unsigned threadCount() { return pool().workers() + 1; }

}  // namespace dc

#endif
