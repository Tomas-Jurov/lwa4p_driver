/**
 * @file can_bus.cpp
 * @brief SocketCAN implementation of CanBus and the make_can_bus() factory.
 */

#include "lwa4p_canopen_driver/can_bus.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <stdexcept>

#include "lwa4p_canopen_driver/sim_bus.hpp"

namespace lwa4p_canopen
{
namespace
{

/**
 * @brief CanBus on a Linux SocketCAN raw socket.
 *
 * The interface must already be up, e.g.
 * `sudo ip link set can0 up type can bitrate 500000`.
 */
class SocketCanBus : public CanBus
{
public:
  /// @throws std::runtime_error if the interface is missing, down or cannot be bound.
  explicit SocketCanBus(const std::string & name)
  {
    fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) {
      throw std::runtime_error("cannot create a CAN socket");
    }
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, name.c_str(), IFNAMSIZ - 1);
    if (ioctl(fd_, SIOCGIFFLAGS, &ifr) < 0 || !(ifr.ifr_flags & IFF_UP)) {
      close(fd_);
      throw std::runtime_error(
              name + " is missing or DOWN (PCAN unplugged? udev rule not installed?). "
              "Fix: sudo ip link set " + name + " up type can bitrate 500000");
    }
    ioctl(fd_, SIOCGIFINDEX, &ifr);
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      close(fd_);
      throw std::runtime_error("cannot bind to " + name);
    }
  }

  ~SocketCanBus() override {close(fd_);}

  bool send(const CanFrame & frame) override
  {
    can_frame f{};
    f.can_id = frame.id;
    f.can_dlc = frame.dlc;
    std::memcpy(f.data, frame.data, 8);
    // MSG_DONTWAIT: a full TX queue must not stall the real-time cycle
    return ::send(fd_, &f, sizeof(f), MSG_DONTWAIT) == static_cast<ssize_t>(sizeof(f));
  }

  bool receive(CanFrame & frame, int timeout_ms) override
  {
    pollfd p{fd_, POLLIN, 0};
    if (poll(&p, 1, timeout_ms) <= 0) {
      return false;
    }
    can_frame f{};
    if (read(fd_, &f, sizeof(f)) != static_cast<ssize_t>(sizeof(f)) || (f.can_id & CAN_ERR_FLAG)) {
      return false;   // short read or error frame
    }
    frame.id = f.can_id & CAN_SFF_MASK;
    frame.dlc = f.can_dlc;
    std::memcpy(frame.data, f.data, 8);
    return true;
  }

private:
  int fd_{-1};    ///< Socket file descriptor.
};

}  // namespace

std::unique_ptr<CanBus> make_can_bus(const std::string & name, const std::vector<uint8_t> & nodes)
{
  if (name == "sim") {
    return std::make_unique<SimBus>(nodes);
  }
  return std::make_unique<SocketCanBus>(name);
}

}  // namespace lwa4p_canopen
