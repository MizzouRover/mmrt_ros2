#include "mission_node.hpp"
#include "rclcpp/executors.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MissionNode>("mission_node");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
