#ifndef MISSION_NODE_HPP
#define MISSION_NODE_HPP

#include "rclcpp/node.hpp"
#include "mission_control/msg/error_code.hpp"
#include "mission_control/msg/rover_status.hpp"
#include <string>
#include <functional>
#include <cstdint>

using RecoveryCallback = std::function<int()>;

class MissionNode : public rclcpp::Node {
public:
	MissionNode(std::string name);
	~MissionNode();

	void addRecoveryCallback(uint8_t code, RecoveryCallback callback);
	void setStatus(uint8_t status);
	mission_control::msg::RoverStatus getStatus();

private:
	void callback(const mission_control::msg::ErrorCode::SharedPtr msg);
	std::map<uint8_t, RecoveryCallback> registry;

	rclcpp::Subscription<mission_control::msg::ErrorCode>::SharedPtr sub;
	rclcpp::Publisher<mission_control::msg::RoverStatus>::SharedPtr pub;
	mission_control::msg::RoverStatus status;
};

#endif
