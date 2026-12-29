/**
 * @file grasp_source_main.cpp
 * @brief Entry point for the grasp source.
 */
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "g1_perception/grasp_source_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<g1_perception::G1GraspSource>(rclcpp::NodeOptions()));
    rclcpp::shutdown();
    return 0;
}
