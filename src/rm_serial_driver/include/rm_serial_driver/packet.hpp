#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "rm_serial_driver/crc.hpp"

namespace rm_serial_driver
{
// Wire format shared with the controller, little endian, no padding.
constexpr uint8_t kHeader = 0x5A;
struct ReceivePacket
{
  uint8_t header = kHeader;                       // 0
  uint8_t robot_id;                               // 1
  uint8_t game_process;                           // 2
  uint16_t remain_time;                           // 3..4
  uint16_t current_hp;                            // 5..6
  uint16_t projectile_allowance;                  // 7..8
  uint16_t base_hp;                               // 9..10
  uint8_t fortress_status;                        // 11
  uint8_t friendly_supply_zone_non_exchange;      // 12
  uint8_t friendly_supply_zone_exchange;          // 13
  uint8_t friendly_fortress_gain_point;           // 14
  uint16_t checksum = 0;                          // 15..16
} __attribute__((packed));

struct SendPacket
{
  uint8_t header = kHeader;  // 0
  float vx = 0.0F;           // 1..4
  float vy = 0.0F;           // 5..8
  float vz = 0.0F;           // 9..12
  uint8_t status = 3;        // 13
  uint16_t checksum = 0;     // 14..15
} __attribute__((packed));

static_assert(sizeof(ReceivePacket) == 17);
static_assert(sizeof(SendPacket) == 16);

// Keep at most one candidate frame. A bad candidate may contain the next header.
class FrameDecoder
{
public:
  enum class Result { Pending, BadCrc, Ready };

  Result push(uint8_t byte, ReceivePacket & packet)
  {
    if (size_ == 0 && byte != kHeader) {
      return Result::Pending;
    }
    data_[size_++] = byte;
    if (size_ < data_.size()) {
      return Result::Pending;
    }
    if (crc16::Verify_CRC16_Check_Sum(data_.data(), data_.size())) {
      std::memcpy(&packet, data_.data(), data_.size());
      size_ = 0;
      return Result::Ready;
    }
    auto next = std::find(data_.begin() + 1, data_.end(), kHeader);
    size_ = static_cast<size_t>(data_.end() - next);
    std::move(next, data_.end(), data_.begin());
    return Result::BadCrc;
  }

private:
  std::array<uint8_t, sizeof(ReceivePacket)> data_{};
  size_t size_ = 0;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
