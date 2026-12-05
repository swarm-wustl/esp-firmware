#ifndef ROS_H
#define ROS_H

#include <rmw/qos_profiles.h>
#include <rmw_microxrcedds_c/config.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "fixed_string.h"

namespace ROS {
template <size_t N> using name = Strings::fixed_string<N>;

template <typename Msg> struct message;

template <typename Msg>
concept Described = requires {
  { message<Msg>::type_support() } -> std::same_as<
      const rosidl_message_type_support_t *>;
};

// a message carrying a std_msgs/Header, so the session can stamp it centrally
// rather than every producer remembering to
template <typename Msg>
concept Stamped = requires(Msg &msg) {
  msg.header.stamp.sec;
  msg.header.stamp.nanosec;
  msg.header.frame_id;
};

// RELIABLE is declarable but has not worked against this libmicroros build --
// the agent refuses the datareader and rcl reports a bare RMW_RET_ERROR. The
// middleware is compiled with RMW_UXRCE_MAX_HISTORY 1 while the reliable
// profile asks for depth 10, which is the likeliest cause but unconfirmed
enum class QoS { SENSOR_DATA, RELIABLE };

constexpr const rmw_qos_profile_t *profile_for(QoS qos) {
  return qos == QoS::RELIABLE ? &rmw_qos_profile_default
                              : &rmw_qos_profile_sensor_data;
}

struct receive_kind {};
struct publisher_kind {};
struct stream_kind {};

// the inbound mirror of streams: the session reads each message into a payload
// and pushes it onto a channel it owns, so a consumer on another task only ever
// sees a plain value
template <Described Msg, name Topic, typename Payload, auto Read,
          size_t Depth = 4, QoS Q = QoS::SENSOR_DATA>
struct receives {
  using kind = receive_kind;
  using message_type = Msg;
  using payload_type = Payload;

  static constexpr auto topic = Topic;
  static constexpr auto read = Read;
  static constexpr size_t depth = Depth;
  static constexpr QoS qos = Q;

  static_assert(std::is_invocable_r_v<Payload, decltype(Read), const Msg &>,
                "Read must be callable as Read(message) -> Payload");
};

template <Described Msg, name Topic, QoS Q = QoS::SENSOR_DATA>
struct publishes {
  using kind = publisher_kind;
  using message_type = Msg;

  static constexpr auto topic = Topic;
  static constexpr QoS qos = Q;
};

// a frame named by the payload, as a range names the anchor that answered.
// It returns a fixed width, so the session holds the storage once instead of
// allocating per message
template <auto FrameId, typename Payload>
concept FrameFromPayload =
    requires(const Payload &payload) { FrameId(payload).view(); };

// a publisher that owns the channel feeding it, so a producer on another task
// hands over a plain value and never touches an rcl handle. Fill converts the
// payload into the message; the header is the session's business
template <Described Msg, name Topic, auto FrameId, typename Payload, auto Fill,
          size_t Depth = 8, QoS Q = QoS::SENSOR_DATA>
struct streams {
  using kind = stream_kind;
  using message_type = Msg;
  using payload_type = Payload;

  static constexpr auto topic = Topic;
  static constexpr auto frame_id = FrameId;
  static constexpr auto fill = Fill;
  static constexpr size_t depth = Depth;
  static constexpr QoS qos = Q;

  static constexpr bool frame_per_payload = FrameFromPayload<FrameId, Payload>;

  static_assert(std::invocable<decltype(Fill), Msg &, const Payload &>,
                "Fill must be callable as Fill(message, payload)");
  static_assert(frame_per_payload ||
                    std::convertible_to<decltype(FrameId), const char *>,
                "FrameId must be a name, or callable as FrameId(payload) and "
                "return a fixed_string");
  static_assert(!frame_per_payload || Stamped<Msg>,
                "a frame per payload needs a message with a header");
};

template <typename T>
concept Receives = std::same_as<typename T::kind, receive_kind>;

template <typename T>
concept Publishes = std::same_as<typename T::kind, publisher_kind>;

template <typename T>
concept Streams = std::same_as<typename T::kind, stream_kind>;

template <typename T>
concept Declaration = Receives<T> || Publishes<T> || Streams<T>;

namespace detail {
template <Declaration... Decls> consteval bool topics_unique() {
  if constexpr (sizeof...(Decls) == 0) {
    return true;
  } else {
    const char *topics[]{Decls::topic...};

    for (size_t i = 0; i < sizeof...(Decls); ++i) {
      for (size_t j = i + 1; j < sizeof...(Decls); ++j) {
        const char *a = topics[i];
        const char *b = topics[j];

        while (*a != '\0' && *a == *b) {
          ++a;
          ++b;
        }

        if (*a == *b) {
          return false;
        }
      }
    }

    return true;
  }
}
} // namespace detail

template <name Name, name Namespace, Declaration... Decls> struct node {
  static constexpr auto node_name = Name;
  static constexpr auto node_namespace = Namespace;

  static constexpr size_t subscriptions =
      (0 + ... + (Receives<Decls> ? 1 : 0));
  static constexpr size_t publishers =
      (0 + ... + ((Publishes<Decls> || Streams<Decls>) ? 1 : 0));

  static_assert(subscriptions <= RMW_UXRCE_MAX_SUBSCRIPTIONS,
                "more subscriptions than libmicroros was built for -- raise "
                "RMW_UXRCE_MAX_SUBSCRIPTIONS in colcon.meta and rebuild");
  static_assert(publishers <= RMW_UXRCE_MAX_PUBLISHERS,
                "more publishers than libmicroros was built for -- raise "
                "RMW_UXRCE_MAX_PUBLISHERS in colcon.meta and rebuild");
  static_assert(detail::topics_unique<Decls...>(),
                "two declarations share a topic name");
};
} // namespace ROS

#define SWARM_ROS_MESSAGE(Pkg, Subfolder, Msg)                                 \
  namespace ROS {                                                              \
  template <> struct message<Pkg##__##Subfolder##__##Msg> {                    \
    static const rosidl_message_type_support_t *type_support() {               \
      return ROSIDL_GET_MSG_TYPE_SUPPORT(Pkg, Subfolder, Msg);                 \
    }                                                                          \
  };                                                                           \
  }

#endif
