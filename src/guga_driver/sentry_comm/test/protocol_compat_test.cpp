#include "sentry_comm/protocol_compat.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace {

  struct OldDeformChassisData {
    std::uint8_t deform_control{};
  };

  struct NewDeformChassisData {
    std::uint8_t deform_control{};
    std::uint8_t chassis_controllable{};
  };

  struct OldReceivePacket {};

  struct NewReceivePacket {
    std::uint8_t gimbal_controllable{};
  };

}  // namespace

TEST(ProtocolCompatTest, OldProtocolDoesNotRequireNewFields) {
  OldDeformChassisData deform;
  sentry_comm::setChassisControllable(deform, 1);
  EXPECT_EQ(deform.deform_control, 0);
  EXPECT_FALSE(sentry_comm::gimbalControllable(OldReceivePacket{}).has_value());
}

TEST(ProtocolCompatTest, NewProtocolReadsAndWritesControlFields) {
  NewDeformChassisData deform;
  sentry_comm::setChassisControllable(deform, 1);
  EXPECT_EQ(deform.chassis_controllable, 1);

  NewReceivePacket packet;
  packet.gimbal_controllable = 2;
  const auto controllable = sentry_comm::gimbalControllable(packet);
  ASSERT_TRUE(controllable.has_value());
  EXPECT_EQ(*controllable, 2);
}
