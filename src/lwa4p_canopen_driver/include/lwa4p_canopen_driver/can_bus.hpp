/**
 * @file can_bus.hpp
 * @brief Minimal CAN bus abstraction: SocketCAN on real hardware, or a simulator.
 *
 * The driver only needs two operations, sending one frame and receiving one
 * frame with a timeout, so it can run unchanged against the real arm
 * (SocketCAN, e.g. a PEAK PCAN-USB on `can0`) or against SimBus, which models
 * the SCHUNK drives in software.
 */

#ifndef LWA4P_CANOPEN_DRIVER__CAN_BUS_HPP_
#define LWA4P_CANOPEN_DRIVER__CAN_BUS_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lwa4p_canopen
{

/// One classic CAN 2.0A frame (11-bit identifier, up to 8 data bytes).
struct CanFrame
{
  uint32_t id{0};                            ///< 11-bit CAN identifier (COB-ID).
  uint8_t dlc{0};                            ///< Number of valid bytes in #data (0..8).
  uint8_t data[8]{0, 0, 0, 0, 0, 0, 0, 0};   ///< Payload, little endian as in CANopen.
};

/**
 * @brief Interface of a CAN bus.
 *
 * Implementations must be thread safe: the driver sends from its cycle thread
 * and from service callbacks, and receives from a dedicated receive thread.
 */
class CanBus
{
public:
  virtual ~CanBus() = default;

  /**
   * @brief Queue one frame for transmission. Never blocks.
   * @param frame Frame to send.
   * @return false if the frame was dropped (full TX queue, bus off, ...).
   */
  virtual bool send(const CanFrame & frame) = 0;

  /**
   * @brief Wait for the next received frame.
   * @param[out] frame Received frame (only valid if true is returned).
   * @param timeout_ms Maximum time to wait in milliseconds.
   * @return false if nothing arrived within @p timeout_ms.
   */
  virtual bool receive(CanFrame & frame, int timeout_ms) = 0;
};

/**
 * @brief Create a bus by name.
 * @param name Network interface (`"can0"`, `"can1"`, ...) for SocketCAN, or
 *             `"sim"` for simulated drives (no hardware needed).
 * @param nodes CANopen node IDs of the joints; only used by the simulator.
 * @throws std::runtime_error if the SocketCAN interface is missing or down.
 */
std::unique_ptr<CanBus> make_can_bus(const std::string & name, const std::vector<uint8_t> & nodes);

}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__CAN_BUS_HPP_
