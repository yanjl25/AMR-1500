#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <amr_msgs/msg/mechanism_command.hpp>

// Observes only. This process never creates a ROS publisher or service client.
static void source(const char *topic, const rclcpp::MessageInfo &info) {
    const auto &gid = info.get_rmw_message_info().publisher_gid;
    std::ostringstream hex;
    for (auto byte : gid.data)
        hex << std::hex << std::setfill('0') << std::setw(2) << unsigned(byte);
    std::cout << "{\"kind\":\"command\",\"topic\":\"" << topic
              << "\",\"gid\":\"" << hex.str() << "\"}" << std::endl;
}
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("amr_command_source_readonly");
    auto qos = rclcpp::QoS(rclcpp::KeepLast(128)).best_effort().durability_volatile();
    auto chassis = node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",qos,
        [](geometry_msgs::msg::Twist::ConstSharedPtr, const rclcpp::MessageInfo &info) { source("/cmd_vel",info); });
    auto axes = node->create_subscription<amr_msgs::msg::MechanismCommand>("/mechanism_cmd",qos,
        [](amr_msgs::msg::MechanismCommand::ConstSharedPtr, const rclcpp::MessageInfo &info) { source("/mechanism_cmd",info); });
    const auto begin = std::chrono::steady_clock::now();
    auto beat = begin;
    while (rclcpp::ok() && std::chrono::steady_clock::now()-begin < std::chrono::seconds(90)) {
        rclcpp::spin_some(node);
        const auto now = std::chrono::steady_clock::now();
        if (now-beat >= std::chrono::milliseconds(100)) {
            const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            std::cout << "{\"kind\":\"heartbeat\",\"monotonic_ns\":" << ns << "}" << std::endl;
            beat=now;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    rclcpp::shutdown();
}
