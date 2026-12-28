/**
 * @file sdo_client.hpp
 * @brief Expedited SDO client for reading and writing drive parameters.
 *
 * SDOs (Service Data Objects) give access to any entry of a CANopen device's
 * object dictionary, e.g. `0x6064` (actual position) or `0x6073` (current
 * limit). They are a request/response protocol and are only used for setup;
 * the cyclic set points and feedback travel in PDOs (see Lwa4pSystem).
 */

#ifndef LWA4P_CANOPEN_DRIVER__SDO_CLIENT_HPP_
#define LWA4P_CANOPEN_DRIVER__SDO_CLIENT_HPP_

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "lwa4p_canopen_driver/can_bus.hpp"

namespace lwa4p_canopen
{

/**
 * @brief Expedited (at most 4 data bytes) SDO client.
 *
 * Only one request is in flight at a time. The reply arrives through
 * on_frame(), which the driver's receive thread calls for every SDO response,
 * so SDO transfers can run next to the cyclic PDO traffic.
 * Each request is retried up to 3 times with a 300 ms timeout.
 */
class SdoClient
{
public:
  /// @param bus Bus to send requests on; must outlive this object.
  explicit SdoClient(CanBus & bus) : bus_(bus) {}

  /**
   * @brief Read an object dictionary entry.
   * @param node CANopen node ID (1..127).
   * @param index Object index, e.g. `0x6064`.
   * @param sub Sub-index.
   * @return The value (up to 32 bits; smaller types are in the low bytes).
   * @throws std::runtime_error on timeout or SDO abort.
   */
  uint32_t read(uint8_t node, uint16_t index, uint8_t sub);

  /**
   * @brief Write an object dictionary entry.
   * @param node CANopen node ID (1..127).
   * @param index Object index.
   * @param sub Sub-index.
   * @param value Value to write (low @p size bytes are used).
   * @param size Data size in bytes: 1, 2 or 4.
   * @throws std::runtime_error on timeout or SDO abort.
   */
  void write(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, uint8_t size);

  /**
   * @brief Like read(), but returns std::nullopt instead of throwing.
   *
   * Useful for objects that do not exist on every firmware version.
   */
  std::optional<uint32_t> try_read(uint8_t node, uint16_t index, uint8_t sub);

  /**
   * @brief Feed a received SDO response (COB-ID 0x580 + node) to the client.
   *
   * Called from the receive thread. Frames that do not answer the pending
   * request are ignored.
   */
  void on_frame(const CanFrame & frame);

private:
  /// Send @p request and wait for the matching response (with retries).
  CanFrame transfer(uint8_t node, uint16_t index, uint8_t sub, const CanFrame & request);

  CanBus & bus_;
  std::mutex request_mutex_;      ///< Serialises whole transfers (one request at a time).
  std::mutex mutex_;              ///< Guards the pending-request state below.
  std::condition_variable cv_;    ///< Signalled by on_frame() when the reply arrived.
  bool waiting_{false};           ///< A request is pending.
  bool done_{false};              ///< The pending request has been answered.
  uint8_t node_{0};               ///< Node of the pending request.
  uint16_t index_{0};             ///< Index of the pending request.
  uint8_t sub_{0};                ///< Sub-index of the pending request.
  CanFrame reply_;                ///< Response to the pending request.
};

}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__SDO_CLIENT_HPP_
