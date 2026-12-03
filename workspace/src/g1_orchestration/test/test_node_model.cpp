/**
 * @file test_node_model.cpp
 * @brief The checked-in Groot2 palette still matches what the code registers.
 *
 * A stale palette offers tree authors ports and leaves that no longer exist.
 */

#include <behaviortree_cpp/bt_factory.h>
#include <gmock/gmock.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "g1_orchestration/skill_nodes.hpp"

namespace
{

/// The palette with each node's ports in one order: behaviortree_cpp 4.9 writes them in hash
/// order and 4.11 by name, and the order means nothing to Groot2.
std::string withPortsSorted(const std::string& xml)
{
    std::vector<std::string> lines;
    std::istringstream       in(xml);
    for (std::string line; std::getline(in, line);)
    {
        lines.push_back(line);
    }
    const auto is_port = [](std::string_view line) {
        line.remove_prefix(std::min(line.find_first_not_of(' '), line.size()));
        return line.starts_with("<input_port") || line.starts_with("<output_port") ||
               line.starts_with("<inout_port");
    };
    for (auto first = lines.begin(); first != lines.end();)
    {
        const auto last = std::find_if_not(first, lines.end(), is_port);
        std::ranges::sort(first, last);
        first = last == first ? std::next(first) : last;
    }
    std::string sorted;
    for (const auto& line : lines)
    {
        sorted += line + '\n';
    }
    return sorted;
}

}  // namespace

TEST(NodeModel, TheCheckedInPaletteMatchesTheRegisteredNodes)
{
    auto                         node = std::make_shared<rclcpp::Node>("test_node_model");
    BT::BehaviorTreeFactory      factory;
    g1_orchestration::RosContext context{ node };
    g1_orchestration::registerSkillNodes(factory, context);

    const std::filesystem::path model_file =
        std::filesystem::path(G1_TREES_DIR) / "g1_orchestration_nodes.xml";
    ASSERT_TRUE(std::filesystem::exists(model_file)) << model_file;

    std::ifstream     in(model_file);
    const std::string on_disk{ std::istreambuf_iterator<char>(in),
                               std::istreambuf_iterator<char>() };

    EXPECT_EQ(withPortsSorted(on_disk), withPortsSorted(g1_orchestration::nodeModelXml(factory)))
        << "the Groot2 palette has drifted. Regenerate it:\n"
        << "  ros2 run g1_orchestration g1_bt_node_model "
        << "src/g1_orchestration/trees/g1_orchestration_nodes.xml";
}

int main(int argc, char** argv)
{
    // No other thread exists yet.
    // NOLINTNEXTLINE(concurrency-mt-unsafe)
    setenv("ROS_DOMAIN_ID", "79", 1);
    ::testing::InitGoogleMock(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
