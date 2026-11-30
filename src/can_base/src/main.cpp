#include "can_node.hpp"
#include <memory>
#include "rclcpp/rclcpp.hpp"

int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);

	try {
		EpollEventLoop event_loop;
		auto node = std::make_shared<CanNode>("can_node");

		if (!node->init(&event_loop)) return -1;
		std::thread event_loop_thrd([&event_loop]() { event_loop.run_until_empty(); });
		rclcpp::spin(node);

	} catch (std::runtime_error &e) {
		std::cerr << e.what();
		return 1;
	}

	rclcpp::shutdown();

	return 0;
}
