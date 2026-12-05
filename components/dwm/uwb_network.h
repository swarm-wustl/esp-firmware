#ifndef UWB_NETWORK_H
#define UWB_NETWORK_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

#include "dwm_regs.h"
#include "fixed_string.h"

// a board's short address is its role in the high octet and its index in the
// low one, so an address names its peer without a table and no role's range
// can reach BROADCAST
namespace Uwb {
enum class Role : uint8_t { Robot = 0x01, Anchor = 0x0A };

struct Node {
  Role role;
  uint8_t index;
};

inline constexpr dw1000::PanId PAN{0x5357};

static_assert(PAN != dw1000::ANY_PAN);

constexpr dw1000::ShortAddress address(Node node) {
  return dw1000::ShortAddress{
      static_cast<uint16_t>(std::to_underlying(node.role) << 8 | node.index)};
}

constexpr dw1000::Identity identity(Node node) {
  return {.pan = PAN, .address = address(node)};
}

constexpr std::optional<uint8_t> anchor_index(dw1000::ShortAddress address) {
  const uint16_t raw = std::to_underlying(address);

  return raw >> 8 == std::to_underlying(Role::Anchor)
             ? std::optional{static_cast<uint8_t>(raw & 0xFF)}
             : std::nullopt;
}

// a range names the anchor that answered: sensor_msgs/Range has no peer
// field, and uwb_fix looks the frame up in TF, as the sim's anchor_N frames
// are declared
constexpr Strings::fixed_string<sizeof("anchor_255")>
anchor_frame(uint8_t index) {
  Strings::fixed_string<sizeof("anchor_255")> out{"anchor_"};
  size_t at = sizeof("anchor_") - 1;

  if (index >= 100) {
    out.value[at++] = static_cast<char>('0' + index / 100);
  }
  if (index >= 10) {
    out.value[at++] = static_cast<char>('0' + index / 10 % 10);
  }
  out.value[at] = static_cast<char>('0' + index % 10);

  return out;
}

// one anchor per round, in turn, and the round's low octet as the sequence
struct Turn {
  uint8_t anchor;
  uint8_t sequence;
};

constexpr Turn turn(uint32_t round, uint8_t anchors) {
  return {.anchor = static_cast<uint8_t>(round % anchors),
          .sequence = static_cast<uint8_t>(round)};
}

struct Range {
  uint8_t anchor;
  double meters;
};

constexpr auto range_frame(const Range &range) {
  return anchor_frame(range.anchor);
}
} // namespace Uwb

#endif
