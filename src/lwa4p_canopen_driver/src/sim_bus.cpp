/**
 * @file sim_bus.cpp
 * @brief Simulated SCHUNK ERB drives (see SimBus).
 */

#include "lwa4p_canopen_driver/sim_bus.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>

#include "lwa4p_canopen_driver/canopen.hpp"

namespace lwa4p_canopen
{
namespace
{
constexpr double kSyncRateHz = 125.0;       ///< 8 ms cycle, to convert LWA4P_SIM_FAULT seconds.
constexpr int kCommutationTicks = 50;       ///< Commutation search length (cycles, 0.4 s).
constexpr double kTrackingGain = 0.6;       ///< Fraction of the set point error closed per cycle.
constexpr int16_t kEnabledCurrent = 50;     ///< Reported motor current when enabled (mA).
}  // namespace

SimBus::SimBus(const std::vector<uint8_t> & nodes)
{
  for (auto n : nodes) {
    Drive d;
    d.id = n;
    d.position = 1000 * (n - 3);       // joints are not all at zero
    drives_[n] = d;
  }
  // LWA4P_SIM_FAULT="node:seconds"
  if (const char * spec = std::getenv("LWA4P_SIM_FAULT")) {
    const std::string s(spec);
    const auto c = s.find(':');
    if (c != std::string::npos) {
      fault_node_ = std::stoi(s.substr(0, c));
      fault_ticks_ = static_cast<int>(std::stod(s.substr(c + 1)) * kSyncRateHz);
    }
  }
}

uint16_t SimBus::Drive::status() const
{
  uint16_t s = 0x8200;   // SCHUNK: bit 15 set, bit 9 "remote"
  switch (state) {
    case State::NotReady: return s;
    case State::Disabled: return s | 0x0060;
    case State::Ready: return s | 0x0031;
    case State::SwitchedOn: return s | 0x0033;
    case State::Enabled: return s | 0x0037 | ((cw & 0x10) ? canopen::kSwIpActive : 0);
    case State::Fault: return s | 0x0028;
  }
  return s;
}

void SimBus::push(const CanFrame & f)
{
  rx_.push_back(f);
  cv_.notify_one();
}

bool SimBus::receive(CanFrame & frame, int timeout_ms)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {return !rx_.empty();})) {
    return false;
  }
  frame = rx_.front();
  rx_.pop_front();
  return true;
}

void SimBus::apply_controlword(Drive & d)
{
  using S = Drive::State;
  const uint16_t c = d.cw & 0x8F;
  // only a fault reset leaves "fault" and the latched power-up state
  if (d.state == S::Fault || d.state == S::NotReady) {
    if (d.cw & canopen::kCwFaultReset) {
      d.state = S::Disabled;
    }
    return;
  }
  if ((c & 0x02) == 0) {
    d.state = S::Disabled;
  } else if (c == canopen::kCwShutdown) {
    d.state = S::Ready;
  } else if (c == canopen::kCwSwitchOn && d.state != S::Disabled) {
    d.state = S::SwitchedOn;
  } else if (c == canopen::kCwEnable && (d.state == S::SwitchedOn || d.state == S::Enabled)) {
    if (d.state != S::Enabled) {
      d.enabled_ticks = 0;
    }
    d.state = S::Enabled;
  }
}

void SimBus::on_sync()
{
  using S = Drive::State;
  for (auto & [id, d] : drives_) {
    if (!d.operational) {
      continue;
    }
    if (d.state == S::Enabled) {
      ++d.enabled_ticks;
      if (d.cw & 0x10) {      // interpolation active
        if (!d.commutated && ++d.commutation_ticks > kCommutationTicks) {
          d.commutated = true;
        }
        if (d.commutated) {
          d.position += static_cast<int32_t>(kTrackingGain * (d.target - d.position));
        }
      }
      if (id == fault_node_ && d.enabled_ticks >= fault_ticks_) {
        // injected undervoltage: EMCY 0x3222, error register 0x05, SCHUNK code 0x74
        fault_node_ = -1;
        d.state = S::Fault;
        CanFrame e;
        e.id = canopen::kEmcy + id;
        e.dlc = 8;
        e.data[0] = canopen::kEmcyUndervoltage & 0xFF;
        e.data[1] = canopen::kEmcyUndervoltage >> 8;
        e.data[2] = 0x05;
        e.data[3] = 0x74;
        push(e);
      }
    }
    // TPDO 1: statusword, current, position
    CanFrame t;
    t.id = canopen::kTpdo1 + id;
    t.dlc = 8;
    const uint16_t st = d.status();
    const int16_t current = d.state == S::Enabled ? kEnabledCurrent : 0;
    std::memcpy(t.data, &st, 2);
    std::memcpy(t.data + 2, &current, 2);
    std::memcpy(t.data + 4, &d.position, 4);
    push(t);
  }
}

void SimBus::on_sdo(Drive & d, const CanFrame & f)
{
  namespace co = canopen;
  const uint16_t index = f.data[1] | (f.data[2] << 8);
  const uint8_t sub = f.data[3];
  CanFrame r;
  r.id = co::kSdoResponse + d.id;
  r.dlc = 8;
  r.data[1] = f.data[1];
  r.data[2] = f.data[2];
  r.data[3] = sub;
  if (f.data[0] == co::kSdoUpload) {
    // read: answer with the value; the command byte encodes the data size
    // (0x4F = 1 byte, 0x4B = 2 bytes, 0x43 = 4 bytes)
    int32_t v = 0;
    uint8_t cmd = 0x43;
    if (index == co::kPositionActual) {
      v = d.position;
    } else if (index == co::kStatusword) {
      v = d.status();
      cmd = 0x4B;
    } else if (index == co::kSoftwarePositionLimit) {
      v = sub == 1 ? -170000 : 170000;
    } else if (index == co::kCommutationState) {
      v = d.commutated ? 3 : 0;
      cmd = 0x4F;
    } else if (index == co::kModesOfOperationDisplay) {
      v = d.mode;
      cmd = 0x4F;
    } else if (index == co::kInterpolationTimePeriod) {
      v = sub == 1 ? 8 : -3;
      cmd = 0x4F;
    } else if (index == co::kMotorRatedCurrent) {
      v = d.id <= 6 ? 7000 : 1409;          // rated current, mA (ERB 145 / ERB 115)
    } else if (index == co::kMaxCurrent) {
      v = d.max_current;
      cmd = 0x4B;
    } else if (index == co::kRpdo1Mapping || index == co::kTpdo1Mapping) {
      // sub 0 = number of entries
      static const uint32_t rmap[] = {3, co::kRpdo1Map[0], co::kRpdo1Map[1], co::kRpdo1Map[2]};
      static const uint32_t tmap[] = {3, co::kTpdo1Map[0], co::kTpdo1Map[1], co::kTpdo1Map[2]};
      v = static_cast<int32_t>(index == co::kRpdo1Mapping ? rmap[sub] : tmap[sub]);
    } else if (index == 0x1003) {           // pre-defined error field
      v = sub == 0 ? 0 : co::kEmcyUndervoltage;
    } else {
      r.data[0] = co::kSdoAbort;
      const uint32_t abort = 0x06020000;    // "object does not exist"
      std::memcpy(r.data + 4, &abort, 4);
      push(r);
      return;
    }
    r.data[0] = cmd;
    std::memcpy(r.data + 4, &v, 4);
  } else {
    // write: only the objects the driver writes have an effect
    if (index == co::kModesOfOperation) {
      d.mode = static_cast<int8_t>(f.data[4]);
    } else if (index == co::kMaxCurrent) {
      std::memcpy(&d.max_current, f.data + 4, 2);
    }
    r.data[0] = 0x60;                       // write confirmed
  }
  push(r);
}

bool SimBus::send(const CanFrame & f)
{
  namespace co = canopen;
  std::lock_guard<std::mutex> lock(mutex_);
  if (f.id == co::kNmt) {
    // byte 0 = command, byte 1 = node (0 = all)
    for (auto & [id, d] : drives_) {
      if (f.data[1] == 0 || f.data[1] == id) {
        d.operational = f.data[0] == co::kNmtStart;
      }
    }
  } else if (f.id == co::kSync) {
    on_sync();
  } else if (f.id > co::kRpdo1 && f.id < co::kRpdo1 + 0x80) {
    auto it = drives_.find(static_cast<uint8_t>(f.id - co::kRpdo1));
    if (it != drives_.end() && it->second.operational) {
      std::memcpy(&it->second.cw, f.data, 2);
      std::memcpy(&it->second.target, f.data + 4, 4);
      apply_controlword(it->second);
    }
  } else if (f.id > co::kSdoRequest && f.id < co::kSdoRequest + 0x80) {
    auto it = drives_.find(static_cast<uint8_t>(f.id - co::kSdoRequest));
    if (it != drives_.end()) {
      on_sdo(it->second, f);
    }
  }
  return true;
}

}  // namespace lwa4p_canopen
