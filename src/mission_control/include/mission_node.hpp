#ifndef MISSION_NODE_HPP
#define MISSION_NODE_HPP

#include "rclcpp/node.hpp"
#include <string>

class MissionNode : public rclcpp::Node {
public:
	MissionNode(std::string name);
	~MissionNode();
private:

};

#endif
