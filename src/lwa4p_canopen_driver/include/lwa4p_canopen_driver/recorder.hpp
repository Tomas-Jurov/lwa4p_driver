/**
 * @file recorder.hpp
 * @brief "Black box" ring buffer of the last seconds of joint data.
 *
 * Every CAN cycle the driver pushes one Sample. After a fault (or on the
 * `~/dump` service) the buffer is written to
 * `~/.ros/lwa4p_canopen_<tag>_<date>_<time>.csv`, so you can see what every
 * joint did right before the problem.
 */

#ifndef LWA4P_CANOPEN_DRIVER__RECORDER_HPP_
#define LWA4P_CANOPEN_DRIVER__RECORDER_HPP_

#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace lwa4p_canopen
{

/// Maximum number of joints the driver (and a Sample) supports.
constexpr size_t kMaxJoints = 6;

/// Data of all joints in one CAN cycle.
struct Sample
{
  double t{0.0};                                ///< Time in s (steady clock).
  float dt_ms{0.0F};                            ///< Time since the previous cycle in ms.
  std::array<int32_t, kMaxJoints> target{};     ///< Set point sent to the drive (milli-degrees).
  std::array<int32_t, kMaxJoints> actual{};     ///< Measured position (milli-degrees).
  std::array<int16_t, kMaxJoints> current{};    ///< Motor current (object 0x6077, mA).
  std::array<uint16_t, kMaxJoints> status{};    ///< CiA 402 statusword (object 0x6041).
};

/**
 * @brief Thread-safe fixed-size ring buffer of Samples with CSV export.
 */
class Recorder
{
public:
  /**
   * @param capacity Number of samples kept (e.g. 10 s / 8 ms = 1250).
   * @param joints Joint names, used for the CSV column headers.
   */
  Recorder(size_t capacity, std::vector<std::string> joints);

  /// Append a sample; the oldest one is overwritten when the buffer is full.
  void push(const Sample & sample);

  /**
   * @brief Write the buffer to a CSV file in `~/.ros`.
   * @param tag Part of the file name, e.g. `"fault"` or `"manual"`.
   * @param notes Lines written as `# ...` comments at the top of the file.
   * @return Path of the written file. Times in the file are relative to the
   *         newest sample (so they are negative).
   */
  std::string dump(const std::string & tag, const std::vector<std::string> & notes);

private:
  std::mutex mutex_;
  std::vector<Sample> ring_;
  std::vector<std::string> joints_;
  size_t head_{0};    ///< Index the next sample is written to.
  size_t count_{0};   ///< Number of valid samples (<= capacity).
};

}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__RECORDER_HPP_
