#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

namespace amr_safety_guard
{

struct LatencyStats
{
  std::size_t count{0};
  double mean_us{0.0};
  double p50_us{0.0};
  double p95_us{0.0};
  double p99_us{0.0};
  double max_us{0.0};
};

// Fixed-capacity ring buffer with preallocated scratch storage (zero heap alloc on hot path).
class LatencyTracker
{
public:
  explicit LatencyTracker(std::size_t capacity = 500)
  : capacity_(std::max<std::size_t>(1, capacity)),
    samples_(capacity_, 0.0),
    scratch_(capacity_, 0.0)
  {
  }

  void record(double sample_us) noexcept
  {
    if (!std::isfinite(sample_us) || sample_us < 0.0) {
      return;
    }
    samples_[write_idx_] = sample_us;
    write_idx_ = (write_idx_ + 1) % capacity_;
    if (count_ < capacity_) {
      ++count_;
    }
  }

  LatencyStats snapshot()
  {
    LatencyStats stats;
    if (count_ == 0) {
      return stats;
    }

    const std::size_t n = count_;
    std::copy_n(samples_.begin(), n, scratch_.begin());
    auto end_it = scratch_.begin() + static_cast<std::ptrdiff_t>(n);
    std::sort(scratch_.begin(), end_it);

    const double sum = std::accumulate(scratch_.begin(), end_it, 0.0);
    stats.count = n;
    stats.mean_us = sum / static_cast<double>(n);
    stats.p50_us = nearest_rank(scratch_, n, 0.50);
    stats.p95_us = nearest_rank(scratch_, n, 0.95);
    stats.p99_us = nearest_rank(scratch_, n, 0.99);
    stats.max_us = scratch_[n - 1];
    return stats;
  }

  void reset() noexcept
  {
    count_ = 0;
    write_idx_ = 0;
  }

  std::size_t count() const noexcept { return count_; }
  std::size_t capacity() const noexcept { return capacity_; }

private:
  static double nearest_rank(const std::vector<double> & sorted, std::size_t n, double p) noexcept
  {
    const double raw = std::ceil(p * static_cast<double>(n));
    const std::size_t idx =
      (raw <= 1.0) ? 0 : std::min<std::size_t>(static_cast<std::size_t>(raw) - 1, n - 1);
    return sorted[idx];
  }

  std::size_t capacity_{500};
  std::vector<double> samples_;
  std::vector<double> scratch_;
  std::size_t count_{0};
  std::size_t write_idx_{0};
};

}  // namespace amr_safety_guard
