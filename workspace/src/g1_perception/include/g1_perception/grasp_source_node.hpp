#ifndef G1_PERCEPTION__GRASP_SOURCE_NODE_HPP_
#define G1_PERCEPTION__GRASP_SOURCE_NODE_HPP_

/**
 * @file grasp_source_node.hpp
 * @brief Answers for six-DoF grasps on a tracked object: its points to the grasp model, the model's
 *        grasps back for either hand.
 */

#include <rmw/types.h>

#include <canopy_msgs/msg/instance_mask_array.hpp>
#include <chrono>
#include <cstdint>
#include <graspgenx_inference_msgs/srv/propose_grasps.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vector>

#include "canopy_perception/depth_history.hpp"
#include "g1_msgs/srv/generate_grasps.hpp"

namespace g1_perception
{

/**
 * @brief Serves GenerateGrasps with graspgenx_inference's grasps.
 *
 * The object's points are cut out of the depth frame its mask was cut from and handed over with z
 * up. The model knows one hand; the other's grasps are that hand's in the mirrored scene, for hands
 * that are mirror images of each other. A request waits for the model without blocking the node,
 * and is refused when the model has not answered in time.
 */
class G1GraspSource : public rclcpp::Node
{
public:
    explicit G1GraspSource(const rclcpp::NodeOptions& options);

private:
    using GenerateGrasps = g1_msgs::srv::GenerateGrasps;
    using ProposeGrasps  = graspgenx_inference_msgs::srv::ProposeGrasps;

    void onMasks(canopy_msgs::msg::InstanceMaskArray::ConstSharedPtr masks);
    void onDepth(sensor_msgs::msg::Image::ConstSharedPtr depth);
    void onRequest(
        const std::shared_ptr<rmw_request_id_t>&        id,
        const std::shared_ptr<GenerateGrasps::Request>& request);

    /// Pairs the latest masks with their depth frame: a best-effort frame may come after them.
    void pairLatest();
    /// The object's points in the up frame, reflected through its x-z plane with `mirror`; nothing,
    /// with the reason in `why`, when they cannot be had.
    [[nodiscard]] std::optional<sensor_msgs::msg::PointCloud2>
         objectCloud(const std::string& object_id, bool mirror, std::string& why);
    void refuse(rmw_request_id_t& id, const std::string& why);
    /// Refuses the requests the model has had for longer than model_timeout_s_.
    void refuseOverdue();

    /// A request the model works on.
    struct Asked
    {
        std::shared_ptr<rmw_request_id_t>     id;
        std::string                           object_id;
        std::int64_t                          sent;  ///< What the model's client calls it.
        std::chrono::steady_clock::time_point until;
    };

    rclcpp::Subscription<canopy_msgs::msg::InstanceMaskArray>::SharedPtr masks_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr             depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr        info_sub_;
    rclcpp::Client<ProposeGrasps>::SharedPtr                             model_;
    rclcpp::Service<GenerateGrasps>::SharedPtr                           service_;
    std::vector<Asked>                                                   asked_;
    rclcpp::TimerBase::SharedPtr                                         overdue_timer_;

    tf2_ros::Buffer            tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    canopy_perception::DepthHistory                     depth_history_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr        camera_info_;
    canopy_msgs::msg::InstanceMaskArray::ConstSharedPtr latest_;
    /// The newest masks whose depth frame is here, with it: a request can come after the frame has
    /// left the history.
    canopy_msgs::msg::InstanceMaskArray::ConstSharedPtr masks_;
    sensor_msgs::msg::Image::ConstSharedPtr             masks_depth_;

    std::string hand_;
    bool        mirror_other_hand_;
    int         max_grasps_;
    double      max_mask_age_s_;
    double      model_timeout_s_;
    std::string up_frame_;
    int         mask_erosion_px_;
    double      min_depth_m_;
    double      max_depth_m_;
    double      depth_gate_m_;
};

}  // namespace g1_perception

#endif  // G1_PERCEPTION__GRASP_SOURCE_NODE_HPP_
