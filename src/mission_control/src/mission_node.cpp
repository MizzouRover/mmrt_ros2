#include "mission_node.hpp"

MissionNode::MissionNode(std::string name)
	: Node(name)
{
	sub = create_subscription<mission_control::msg::ErrorCode>(
			"/rover/errors", 10,
			std::bind(&MissionNode::callback, this,
				std::placeholders::_1));

	pub = create_publisher<mission_control::msg::RoverStatus>(
			"/rover/status", 0);

	status.status = mission_control::msg::RoverStatus::IDLE;
	pub->publish(status);
}

MissionNode::~MissionNode()
{}

void MissionNode::setStatus(uint8_t status)
{
	this->status.status = status;
	pub->publish(this->status);
	RCLCPP_INFO(this->get_logger(), "Switching to status %d", status);
	return;
}

mission_control::msg::RoverStatus MissionNode::getStatus()
{
	return status;
}

void MissionNode::callback(const mission_control::msg::ErrorCode::SharedPtr msg)
{
	auto it = registry.find(msg->code);
	if (it != registry.end()) {
		it->second();
	} else {
		RCLCPP_ERROR(this->get_logger(), "No recovery behavior defined for error code: %d", msg->code);
	}
}

void MissionNode::addRecoveryCallback(const uint8_t code,
		const RecoveryCallback callback)
{
	registry[code] = callback;
	return;
}
