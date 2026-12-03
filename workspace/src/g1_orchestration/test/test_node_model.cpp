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

/// The attribute behaviortree_cpp 4.11 stamps its own version in, on the palette's root.
constexpr std::string_view kVersionAttribute{ " BTCPP_version=\"" };

/// The palette as Groot2 reads it: each node's ports in one order and no writer's version.
/// behaviortree_cpp 4.9 writes ports in hash order and no version, 4.11 by name and its version.
std::string canonicalPalette(const std::string& xml)
{
    std::vector<std::string> lines;
    std::istringstream       in(xml);
    for (std::string line; std::getline(in, line);)
    {
        if (const auto at = line.find(kVersionAttribute); at != std::string::npos)
        {
            const auto end = line.find('"', at + kVersionAttribute.size());
            line.erase(at, end == std::string::npos ? std::string::npos : end + 1 - at);
        }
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

TEST(NodeModel, PaletteComparisonIgnoresPortOrderAndTheWritersVersion)
{
    const std::string old_writer = "<root BTCPP_format=\"4\">\n"
                                   "    <Action ID=\"Turn\">\n"
                                   "        <input_port name=\"yaw\"/>\n"
                                   "        <input_port name=\"frame\"/>\n"
                                   "    </Action>\n"
                                   "</root>\n";
    const std::string new_writer = "<root BTCPP_format=\"4\" BTCPP_version=\"4.11\">\n"
                                   "    <Action ID=\"Turn\">\n"
                                   "        <input_port name=\"frame\"/>\n"
                                   "        <input_port name=\"yaw\"/>\n"
                                   "    </Action>\n"
                                   "</root>\n";
    EXPECT_EQ(canonicalPalette(old_writer), canonicalPalette(new_writer));

    // A port that moves to another node is a change.
    const std::string moved = "<root BTCPP_format=\"4\">\n"
                              "    <Action ID=\"Turn\">\n"
                              "        <input_port name=\"yaw\"/>\n"
                              "    </Action>\n"
                              "    <input_port name=\"frame\"/>\n"
                              "</root>\n";
    EXPECT_NE(canonicalPalette(old_writer), canonicalPalette(moved));
}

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

    EXPECT_EQ(canonicalPalette(on_disk), canonicalPalette(g1_orchestration::nodeModelXml(factory)))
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
