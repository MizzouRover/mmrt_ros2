#include "mission_node.hpp"
#include "rclcpp/executors.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MissionNode>("mission_node");

    node->addRecoveryCallback(0,
		    [node]() -> int {
		    	node->setStatus(mission_control::msg::RoverStatus::RUNNING);
			return 0;
		    });

    node->addRecoveryCallback(1,
		    [node]() -> int {
		    	node->setStatus(mission_control::msg::RoverStatus::RECOVERING);
			return 0;
		    });

    node->addRecoveryCallback(2,
		    [node]() -> int {
		    	node->setStatus(mission_control::msg::RoverStatus::BROKEN);
			return 0;
		    });

    node->addRecoveryCallback(3,
		    [node]() -> int {
		    	node->setStatus(mission_control::msg::RoverStatus::CRITICAL);
			return 0;
		    });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
