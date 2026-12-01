// Test/diagnostic helper: identify the actual DDS writer of each TF edge.
// Humble rclpy discards MessageInfo, so use rclcpp's RMW publisher GID here.
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

std::string identity(const uint8_t * data)
{
  std::ostringstream stream;
  for (size_t i = 0; i < 16; ++i) {
    stream << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(data[i]);
  }
  return stream.str();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  auto node = std::make_shared<rclcpp::Node>("tf_source_audit", options);
  using Edge = std::pair<std::string, std::string>;
  std::map<Edge, std::set<std::string>> sources;
  auto callback = [&sources](tf2_msgs::msg::TFMessage::ConstSharedPtr message,
                            const rclcpp::MessageInfo & info) {
    const auto id = identity(info.get_rmw_message_info().publisher_gid.data);
    for (const auto & transform : message->transforms) {
      sources[{transform.header.frame_id, transform.child_frame_id}].insert(id);
    }
  };
  auto dynamic = node->create_subscription<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100), callback);
  auto fixed = node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(100).transient_local().reliable(), callback);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::map<std::string, std::string> names;
  for (const auto & topic : {"/tf", "/tf_static"}) {
    for (const auto & publisher : node->get_publishers_info_by_topic(topic)) {
      names[identity(publisher.endpoint_gid().data())] = publisher.node_name();
    }
  }
  std::cout << "TF_AUDIT_BEGIN\n";
  for (const auto & item : sources) {
    for (const auto & id : item.second) {
      const auto found = names.find(id);
      std::cout << item.first.first << '\t' << item.first.second << '\t' << id << '\t'
                << (found == names.end() ? "UNKNOWN" : found->second) << '\n';
    }
  }
  std::cout << "TF_AUDIT_END\n";
  rclcpp::shutdown();
  return sources.empty() ? 1 : 0;
}
