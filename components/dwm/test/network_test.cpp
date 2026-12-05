#include "dwm_frames.h"
#include "unity.h"
#include "uwb_network.h"

#include <cstdint>
#include <utility>

TEST_CASE("uwb: an address is the role's octet then the index",
          "[uwb_network]") {
  TEST_ASSERT_EQUAL_HEX16(
      0x0A03, std::to_underlying(Uwb::address({Uwb::Role::Anchor, 3})));
  TEST_ASSERT_EQUAL_HEX16(
      0x01FF, std::to_underlying(Uwb::address({Uwb::Role::Robot, 255})));
}

TEST_CASE("uwb: no node is addressed as broadcast", "[uwb_network]") {
  for (const Uwb::Role role : {Uwb::Role::Robot, Uwb::Role::Anchor}) {
    for (int i = 0; i <= UINT8_MAX; ++i) {
      TEST_ASSERT_NOT_EQUAL(
          std::to_underlying(dw1000::BROADCAST),
          std::to_underlying(
              Uwb::address({role, static_cast<uint8_t>(i)})));
    }
  }
}

TEST_CASE("uwb: an anchor's address gives its index back, a robot's nothing",
          "[uwb_network]") {
  const auto anchor = Uwb::anchor_index(Uwb::address({Uwb::Role::Anchor, 12}));

  TEST_ASSERT_TRUE(anchor.has_value());
  TEST_ASSERT_EQUAL_UINT8(12, *anchor);
  TEST_ASSERT_FALSE(
      Uwb::anchor_index(Uwb::address({Uwb::Role::Robot, 12})).has_value());
}

TEST_CASE("uwb: a robot's poll reaches the anchor it names and no other",
          "[uwb_network]") {
  const auto robot = Uwb::identity({Uwb::Role::Robot, 1});
  const auto anchor_2 = Uwb::identity({Uwb::Role::Anchor, 2});
  const auto anchor_3 = Uwb::identity({Uwb::Role::Anchor, 3});

  const dw1000::mac::Header poll{.sequence = 0,
                                 .pan = robot.pan,
                                 .destination = anchor_2.address,
                                 .source = robot.address};

  TEST_ASSERT_TRUE(dw1000::mac::accepts(anchor_2, poll));
  TEST_ASSERT_FALSE(dw1000::mac::accepts(anchor_3, poll));
  TEST_ASSERT_FALSE(dw1000::mac::accepts(robot, poll));
}

TEST_CASE("uwb: an anchor's frame is anchor_ and its index", "[uwb_network]") {
  TEST_ASSERT_EQUAL_STRING("anchor_0", Uwb::anchor_frame(0));
  TEST_ASSERT_EQUAL_STRING("anchor_42", Uwb::anchor_frame(42));
  TEST_ASSERT_EQUAL_STRING("anchor_255", Uwb::anchor_frame(255));
}

TEST_CASE("uwb: rounds take the anchors in turn, the sequence counts on",
          "[uwb_network]") {
  TEST_ASSERT_EQUAL_UINT8(0, Uwb::turn(0, 4).anchor);
  TEST_ASSERT_EQUAL_UINT8(3, Uwb::turn(3, 4).anchor);
  TEST_ASSERT_EQUAL_UINT8(0, Uwb::turn(4, 4).anchor);
  TEST_ASSERT_EQUAL_UINT8(4, Uwb::turn(4, 4).sequence);
  TEST_ASSERT_EQUAL_UINT8(0, Uwb::turn(256, 4).sequence);
}

TEST_CASE("uwb: a range is published in the frame of its anchor",
          "[uwb_network]") {
  TEST_ASSERT_EQUAL_STRING(
      "anchor_3", Uwb::range_frame({.anchor = 3, .meters = 1.5}));
}
