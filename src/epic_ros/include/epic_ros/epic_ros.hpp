// Small helpers shared by every EPIC node in the ROS 2 port.
//
// The ROS 1 code relied on a few global conveniences (ros::Time::now(),
// parameters that convert between int and double, private "~" names, ...).
// This header gives the same behaviour on top of rclcpp so the planner code
// itself could stay as close to the original as possible.
#pragma once

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#define EPIC_ASSERT(cond)                                                                \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      RCLCPP_FATAL(epic_ros::logger(), "assertion failed: %s (%s:%d)", #cond, __FILE__,  \
                   __LINE__);                                                            \
      std::abort();                                                                      \
    }                                                                                    \
  } while (0)

namespace epic_ros {

namespace detail {
struct Context {
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  rclcpp::Logger logger = rclcpp::get_logger("epic");
};
inline Context &context() {
  static Context ctx;
  return ctx;
}
} // namespace detail

// Start ROS and create the single node this process runs. Parameters given by a
// launch file or YAML file are declared automatically, as on the ROS 1
// parameter server.
inline rclcpp::Node::SharedPtr init(int argc, char **argv, const std::string &name) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>(name, options);
  detail::context().clock = node->get_clock();
  detail::context().logger = node->get_logger();
  return node;
}

inline rclcpp::Logger logger() { return detail::context().logger; }
inline rclcpp::Clock &clock() { return *detail::context().clock; }
inline rclcpp::Time now() { return detail::context().clock->now(); }

// A zero time on the ROS clock. rclcpp refuses to compare or subtract times
// from different clocks, and a default-constructed rclcpp::Time is on another one.
inline rclcpp::Time zeroTime() { return rclcpp::Time(0, 0, RCL_ROS_TIME); }

inline void sleep(double seconds) {
  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

// Spin until Ctrl-C, then end the process. Most nodes here keep publishers and
// subscriptions in global variables; leaving directly avoids destroying those
// after the ROS middleware they belong to has already been torn down.
[[noreturn]] inline void spinAndExit(const rclcpp::Node::SharedPtr &node) {
  if (rclcpp::ok()) // false if Ctrl-C came during start-up
    rclcpp::spin(node);
  rclcpp::shutdown();
  std::cout.flush();
  std::fflush(nullptr);
  std::_Exit(0);
}

// Read a parameter into `value`; returns false and leaves it untouched if the
// parameter is not set. Numbers convert between int and double, so "30" in a
// YAML file is accepted where the code wants a double.
template <typename T>
bool getParam(const rclcpp::Node::SharedPtr &node, const std::string &name, T &value) {
  rclcpp::Parameter p;
  if (!node->get_parameter(name, p))
    return false;
  using rclcpp::ParameterType;
  const auto type = p.get_type();
  if constexpr (std::is_arithmetic_v<T>) {
    if (type == ParameterType::PARAMETER_BOOL) {
      value = static_cast<T>(p.as_bool());
      return true;
    }
    if (type == ParameterType::PARAMETER_INTEGER) {
      value = static_cast<T>(p.as_int());
      return true;
    }
    if (type == ParameterType::PARAMETER_DOUBLE) {
      if constexpr (std::is_same_v<T, bool>)
        value = p.as_double() != 0.0;
      else if constexpr (std::is_integral_v<T>)
        value = static_cast<T>(std::llround(p.as_double()));
      else
        value = static_cast<T>(p.as_double());
      return true;
    }
  } else if constexpr (std::is_same_v<T, std::vector<double>>) {
    if (type == ParameterType::PARAMETER_DOUBLE_ARRAY) {
      value = p.as_double_array();
      return true;
    }
    if (type == ParameterType::PARAMETER_INTEGER_ARRAY) {
      const auto ints = p.as_integer_array();
      value.assign(ints.begin(), ints.end());
      return true;
    }
  } else {
    if (type == ParameterType::PARAMETER_STRING) {
      value = p.as_string();
      return true;
    }
  }
  RCLCPP_ERROR(node->get_logger(), "parameter '%s' has the wrong type (%s)", name.c_str(),
               p.get_type_name().c_str());
  return false;
}

template <typename T, typename D>
void param(const rclcpp::Node::SharedPtr &node, const std::string &name, T &value,
           const D &default_value) {
  if (!getParam(node, name, value))
    value = default_value;
}

// Timer on the node's clock. Use ->cancel() and ->reset() to stop and restart it.
template <typename Callback>
rclcpp::TimerBase::SharedPtr createTimer(const rclcpp::Node::SharedPtr &node, double period,
                                         Callback callback) {
  return rclcpp::create_timer(node, node->get_clock(), rclcpp::Duration::from_seconds(period),
                              std::move(callback));
}

// Subscribe and, every time the executor wakes us, handle all messages that are
// already waiting. The ROS 2 executor takes only one message per subscription
// for each round of callbacks, so behind a slow callback (planning takes tens of
// milliseconds) a 200 Hz topic would otherwise fall further and further behind.
template <typename Msg>
typename rclcpp::Subscription<Msg>::SharedPtr
subscribeAll(const rclcpp::Node::SharedPtr &node, const std::string &topic, const rclcpp::QoS &qos,
             std::function<void(const std::shared_ptr<const Msg> &)> callback) {
  auto self = std::make_shared<std::weak_ptr<rclcpp::Subscription<Msg>>>();
  auto sub = node->create_subscription<Msg>(
      topic, qos, [self, callback](const std::shared_ptr<const Msg> first) {
        callback(first);
        auto s = self->lock();
        // Bounded, so a very fast publisher cannot keep us in here for ever.
        for (int i = 0; s && i < 1000; ++i) {
          auto msg = std::make_shared<Msg>();
          rclcpp::MessageInfo info;
          if (!s->take(*msg, info))
            break;
          callback(msg);
        }
      });
  *self = sub;
  return sub;
}

// Replacement for a latched ROS 1 publisher: late subscribers that also ask for
// transient_local durability get the last message.
inline rclcpp::QoS latched() { return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(); }

inline double getYaw(const geometry_msgs::msg::Quaternion &q) {
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  return yaw;
}

inline geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

} // namespace epic_ros
