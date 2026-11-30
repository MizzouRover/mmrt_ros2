#ifndef CAN_NODE
#define CAN_NODE

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "epoll_event_loop.hpp"
#include "socket_can.hpp"
#include "can_base/msg/can_frame.hpp"
#include "can_base/srv/can_broadcast.hpp"

using CanBroadcast = can_base::srv::CanBroadcast;
using CanFrame = can_base::msg::CanFrame;

using std::placeholders::_1;
using std::placeholders::_2;

class CanNode : public rclcpp::Node {
public:
	CanNode(const std::string& node_name);

	bool init(EpollEventLoop *event_loop);
private:
	void sub_callback(const std::shared_ptr<CanFrame> frame);
	void recv_callback(const can_frame& frame);

	rclcpp::Subscription<CanFrame>::SharedPtr sub;
	rclcpp::Publisher<CanFrame>::SharedPtr pub;

	uint32_t node_id;

	SocketCanIntf can_intf;
};

#endif
