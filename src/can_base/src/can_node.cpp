#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/logging.hpp"
#include "can_node.hpp"

void CanNode::sub_callback(const std::shared_ptr<CanFrame> sub_frame)
{
	RCLCPP_INFO(rclcpp::Node::get_logger(), "Incoming request: %d",
			sub_frame->id);

	struct can_frame frame;

	frame.can_id = sub_frame->id;
	frame.len = sub_frame->dlc;
	memcpy(frame.data, sub_frame->data.data(), frame.len);
	can_intf.send_can_frame(frame);

	return;
}

bool CanNode::init(EpollEventLoop *event_loop)
{
	node_id = rclcpp::Node::get_parameter("node_id").as_int();
	std::string interface = rclcpp::Node::get_parameter("interface").as_string();

	if (!can_intf.init(interface, event_loop,
				std::bind(&CanNode::recv_callback, this, _1))) {
		RCLCPP_ERROR(rclcpp::Node::get_logger(),
			"Failed to initialize socket can interface: %s",
			interface.c_str());

		return false;
	}

	RCLCPP_INFO(rclcpp::Node::get_logger(), "node_id: %d", node_id);
	RCLCPP_INFO(rclcpp::Node::get_logger(), "interface: %s", interface.c_str());

	return true;
}

CanNode::CanNode(const std::string& node_name)
	: rclcpp::Node(node_name)
{
	rclcpp::Node::declare_parameter<std::string>("interface", "can0");
	rclcpp::Node::declare_parameter<uint16_t>("node_id", 0);

	sub = this->create_subscription<CanFrame>("can_msgs_out", 0,
			std::bind(&CanNode::sub_callback, this, _1));
	pub = this->create_publisher<CanFrame>("can_msgs_in", 0);
}

void CanNode::recv_callback(const can_frame& frame)
{
	RCLCPP_INFO(rclcpp::Node::get_logger(), "recv_callback reached");

	CanFrame pub_frame;

	pub_frame.id = frame.can_id;
	pub_frame.dlc = frame.len;
	memcpy(pub_frame.data.data(), frame.data, pub_frame.dlc);

	pub->publish(pub_frame);

	return;
}

