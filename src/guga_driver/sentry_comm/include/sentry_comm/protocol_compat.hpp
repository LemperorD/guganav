#pragma once

#include <cstdint>
#include <optional>
#include <type_traits>
#include <utility>

namespace sentry_comm {
  namespace detail {

    template <typename T, typename = void>
    struct HasChassisControllable : std::false_type {};

    template <typename T>
    struct HasChassisControllable<
        T, std::void_t<decltype(std::declval<T&>().chassis_controllable)>>
        : std::true_type {};

    template <typename T, typename = void>
    struct HasGimbalControllable : std::false_type {};

    template <typename T>
    struct HasGimbalControllable<
        T, std::void_t<decltype(std::declval<T&>().gimbal_controllable)>>
        : std::true_type {};

  }  // namespace detail

  // Sentry2Communicator 的新旧协议字段不完全一致。语义节点和 ROS 话题始终可用，
  // 旧协议缺字段时只是不写共享内存，避免整个包因字段不存在而无法构建。
  template <typename DeformChassisData>
  void setChassisControllable(DeformChassisData& data, std::uint8_t value) {
    if constexpr (detail::HasChassisControllable<DeformChassisData>::value) {
      data.chassis_controllable = value;
    }
  }

  template <typename ReceivePacket>
  std::optional<std::uint8_t> gimbalControllable(const ReceivePacket& data) {
    if constexpr (detail::HasGimbalControllable<ReceivePacket>::value) {
      return data.gimbal_controllable;
    }
    return std::nullopt;
  }

}  // namespace sentry_comm
