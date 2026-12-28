/**
 * @file recorder.cpp
 * @brief Ring buffer of joint samples and its CSV export.
 */

#include "lwa4p_canopen_driver/recorder.hpp"

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <utility>

namespace lwa4p_canopen
{

Recorder::Recorder(size_t capacity, std::vector<std::string> joints)
: ring_(capacity), joints_(std::move(joints)) {}

void Recorder::push(const Sample & sample)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ring_[head_] = sample;
  head_ = (head_ + 1) % ring_.size();
  if (count_ < ring_.size()) {
    ++count_;
  }
}

std::string Recorder::dump(const std::string & tag, const std::vector<std::string> & notes)
{
  // copy oldest-to-newest under the lock, write the file without it
  std::vector<Sample> copy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    copy.reserve(count_);
    const size_t start = (head_ + ring_.size() - count_) % ring_.size();
    for (size_t i = 0; i < count_; ++i) {
      copy.push_back(ring_[(start + i) % ring_.size()]);
    }
  }

  char stamp[32];
  const std::time_t now = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
  const char * home = std::getenv("HOME");
  const std::filesystem::path dir = std::filesystem::path(home ? home : "/tmp") / ".ros";
  std::filesystem::create_directories(dir);
  const auto path = dir / ("lwa4p_canopen_" + tag + "_" + stamp + ".csv");

  std::ofstream f(path);
  for (const auto & n : notes) {
    f << "# " << n << "\n";
  }
  f << "t,dt_ms";
  for (const auto & j : joints_) {
    f << "," << j << "_target_mdeg," << j << "_actual_mdeg," << j << "_current," << j << "_status";
  }
  f << "\n";
  const double t0 = copy.empty() ? 0.0 : copy.back().t;   // newest sample = time 0
  char hex[16];
  for (const auto & s : copy) {
    f << s.t - t0 << "," << s.dt_ms;
    for (size_t i = 0; i < joints_.size(); ++i) {
      std::snprintf(hex, sizeof(hex), "0x%04X", s.status[i]);
      f << "," << s.target[i] << "," << s.actual[i] << "," << s.current[i] << "," << hex;
    }
    f << "\n";
  }
  return path.string();
}

}  // namespace lwa4p_canopen
