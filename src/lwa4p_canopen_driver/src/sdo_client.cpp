/**
 * @file sdo_client.cpp
 * @brief Expedited SDO transfers (CiA 301).
 *
 * Frame layout of an expedited SDO (8 bytes):
 * | byte | 0               | 1..2         | 3         | 4..7                    |
 * |------|-----------------|--------------|-----------|-------------------------|
 * |      | command         | index (LE)   | sub-index | data / abort code (LE)  |
 */

#include "lwa4p_canopen_driver/sdo_client.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <thread>

#include "lwa4p_canopen_driver/canopen.hpp"

namespace lwa4p_canopen
{
namespace
{
constexpr int kAttempts = 3;                            ///< Tries per request.
constexpr auto kTimeout = std::chrono::milliseconds(300);  ///< Wait per try.

/// "node 4 object 0x6064:0", for error messages.
std::string where(uint8_t node, uint16_t index, uint8_t sub)
{
  char s[64];
  std::snprintf(s, sizeof(s), "node %d object 0x%04X:%d", node, index, sub);
  return s;
}

/// SDO request frame for @p node with command byte, index and sub-index filled in.
CanFrame make_request(uint8_t node, uint8_t command, uint16_t index, uint8_t sub)
{
  CanFrame req;
  req.id = canopen::kSdoRequest + node;
  req.dlc = 8;
  req.data[0] = command;
  req.data[1] = index & 0xFF;
  req.data[2] = index >> 8;
  req.data[3] = sub;
  return req;
}
}  // namespace

CanFrame SdoClient::transfer(uint8_t node, uint16_t index, uint8_t sub, const CanFrame & request)
{
  std::lock_guard<std::mutex> one_at_a_time(request_mutex_);
  for (int attempt = 0; attempt < kAttempts; ++attempt) {
    std::unique_lock<std::mutex> lock(mutex_);
    node_ = node;
    index_ = index;
    sub_ = sub;
    waiting_ = true;
    done_ = false;
    if (!bus_.send(request)) {
      waiting_ = false;
      lock.unlock();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    if (cv_.wait_for(lock, kTimeout, [this] {return done_;})) {
      waiting_ = false;
      if (reply_.data[0] == canopen::kSdoAbort) {
        uint32_t code;
        std::memcpy(&code, reply_.data + 4, 4);
        char s[32];
        std::snprintf(s, sizeof(s), "0x%08X", code);
        throw std::runtime_error("SDO abort " + std::string(s) + " for " + where(node, index, sub));
      }
      return reply_;
    }
    waiting_ = false;
  }
  throw std::runtime_error("SDO timeout for " + where(node, index, sub));
}

uint32_t SdoClient::read(uint8_t node, uint16_t index, uint8_t sub)
{
  const CanFrame r = transfer(node, index, sub, make_request(node, canopen::kSdoUpload, index, sub));
  uint32_t v;
  std::memcpy(&v, r.data + 4, 4);
  return v;
}

std::optional<uint32_t> SdoClient::try_read(uint8_t node, uint16_t index, uint8_t sub)
{
  try {
    return read(node, index, sub);
  } catch (const std::runtime_error &) {
    return std::nullopt;
  }
}

void SdoClient::write(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, uint8_t size)
{
  const uint8_t command = size == 1 ? canopen::kSdoDownload1 :
    size == 2 ? canopen::kSdoDownload2 : canopen::kSdoDownload4;
  CanFrame req = make_request(node, command, index, sub);
  std::memcpy(req.data + 4, &value, 4);
  transfer(node, index, sub, req);
}

void SdoClient::on_frame(const CanFrame & f)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!waiting_ || f.id != canopen::kSdoResponse + node_) {
    return;
  }
  // a reply carries the index and sub-index of the request it answers
  if (f.data[1] != (index_ & 0xFF) || f.data[2] != (index_ >> 8) || f.data[3] != sub_) {
    return;
  }
  reply_ = f;
  done_ = true;
  cv_.notify_one();
}

}  // namespace lwa4p_canopen
