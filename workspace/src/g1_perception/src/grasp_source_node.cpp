/**
 * @file grasp_source_node.cpp
 * @brief Cuts a tracked object's points out of its depth frame and asks graspgenx_inference for
 *        grasps on them.
 */

#include "g1_perception/grasp_source_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <iterator>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <set>
#include <string_view>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <utility>
#include <vector>

#include "g1_perception/object_geometry.hpp"
#include "g1_perception/object_tracker.hpp"

namespace g1_perception
{
namespace
{

/// Best effort, as the relay publishes; a reliable reader never matches it.
rclcpp::QoS sensorQos()
{
    return rclcpp::QoS(rclcpp::KeepLast(8)).best_effort().durability_volatile();
}

rclcpp::QoS maskQos() { return rclcpp::QoS(rclcpp::KeepLast(2)).reliable().durability_volatile(); }

std::set<std::string_view> labelsOf(const canopy_msgs::msg::InstanceMaskArray& masks)
{
    std::set<std::string_view> labels;
    for (const canopy_msgs::msg::InstanceMask& instance : masks.instances)
    {
        labels.insert(instance.label);
    }
    return labels;
}

/// The track `wanted` names: its id, or the bare name /objects lists beside the one track of it.
/// With several tracks of a name /objects withholds it, and so does this.
std::string_view trackOf(const std::set<std::string_view>& labels, std::string_view wanted)
{
    std::vector<std::string_view> tracks;
    std::ranges::copy_if(labels, std::back_inserter(tracks), [&](std::string_view label) {
        return label != wanted && ObjectTracker::phraseOf(label) == wanted;
    });
    if (tracks.size() == 1)
    {
        return tracks.front();
    }
    return tracks.empty() && labels.contains(wanted) ? wanted : std::string_view{};
}

/// A grasp found in the scene mirrored through the x-z plane, as the other hand's: reflected back,
/// its own x axis reversed too, so that the frame stays right-handed.
geometry_msgs::msg::Pose mirrored(const geometry_msgs::msg::Pose& pose)
{
    // diag(1, -1, 1) R diag(-1, 1, 1)
    tf2::Quaternion orientation;
    tf2::fromMsg(pose.orientation, orientation);
    const tf2::Matrix3x3 r(orientation);
    const tf2::Matrix3x3
        out(-r[0][0], r[0][1], r[0][2], r[1][0], -r[1][1], -r[1][2], -r[2][0], r[2][1], r[2][2]);
    out.getRotation(orientation);
    geometry_msgs::msg::Pose result = pose;
    result.position.y               = -pose.position.y;
    result.orientation              = tf2::toMsg(orientation.normalized());
    return result;
}

}  // namespace

G1GraspSource::G1GraspSource(const rclcpp::NodeOptions& options)
  : rclcpp::Node("g1_grasp_source", options)
  , tf_buffer_(get_clock())
  , tf_listener_(tf_buffer_)
  , depth_history_(
        declare_parameter<double>("depth_history_s", 5.0),
        declare_parameter<double>("stamp_tolerance_ms", 130.0) / 1000.0,
        static_cast<std::size_t>(declare_parameter<int>("depth_history_max_frames", 150)))
  , hand_(declare_parameter<std::string>("hand", "right"))
  , mirror_other_hand_(declare_parameter<bool>("mirror_other_hand", false))
  , max_grasps_(static_cast<int>(declare_parameter<int>("max_grasps", 600)))
  , max_mask_age_s_(declare_parameter<double>("max_mask_age_s", 5.0))
  , model_timeout_s_(declare_parameter<double>("model_timeout_s", 30.0))
  , up_frame_(declare_parameter<std::string>("up_frame", "odom"))
  , mask_erosion_px_(static_cast<int>(declare_parameter<int>("mask_erosion_px", 1)))
  , min_depth_m_(declare_parameter<double>("min_depth_m", 0.15))
  , max_depth_m_(declare_parameter<double>("max_depth_m", 2.5))
  , depth_gate_m_(declare_parameter<double>("depth_gate_m", 0.15))
{
    masks_sub_ = create_subscription<canopy_msgs::msg::InstanceMaskArray>(
        "tracked_masks",
        maskQos(),
        [this](canopy_msgs::msg::InstanceMaskArray::ConstSharedPtr masks) {
            onMasks(std::move(masks));
        });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "depth/image_raw",
        sensorQos(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr depth) { onDepth(std::move(depth)); });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "depth/camera_info",
        sensorQos(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
            camera_info_ = std::move(info);
        });
    model_   = create_client<ProposeGrasps>("propose_grasps");
    service_ = create_service<GenerateGrasps>(
        "~/generate_grasps",
        [this](
            const std::shared_ptr<rmw_request_id_t>&        id,
            const std::shared_ptr<GenerateGrasps::Request>& request) { onRequest(id, request); });
    overdue_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { refuseOverdue(); });
}

void G1GraspSource::onDepth(sensor_msgs::msg::Image::ConstSharedPtr depth)
{
    if (depth->encoding != "32FC1")
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(),
            *get_clock(),
            5000,
            "depth is %s; this node reads 32FC1 metres",
            depth->encoding.c_str());
        return;
    }
    depth_history_.push(std::move(depth));
}

void G1GraspSource::onMasks(canopy_msgs::msg::InstanceMaskArray::ConstSharedPtr masks)
{
    latest_ = std::move(masks);
    pairLatest();
}

void G1GraspSource::pairLatest()
{
    if (latest_ == nullptr || latest_ == masks_)
    {
        return;
    }
    const double stamp_s = canopy_perception::DepthHistory::stampSeconds(latest_->header);
    if (auto depth = depth_history_.at(stamp_s); depth != nullptr)
    {
        masks_       = latest_;
        masks_depth_ = std::move(depth);
    }
}

std::optional<sensor_msgs::msg::PointCloud2>
G1GraspSource::objectCloud(const std::string& object_id, bool mirror, std::string& why)
{
    pairLatest();
    if (masks_ == nullptr || camera_info_ == nullptr)
    {
        why = "no tracked masks with their depth frame, or no camera_info yet; is perception "
              "running?";
        return std::nullopt;
    }
    // Against the newest depth frame, on the camera's own clock: masks long behind it may show the
    // object where it no longer stands.
    using canopy_perception::DepthHistory;
    const auto   newest   = depth_history_.atOrBefore(std::numeric_limits<double>::max());
    const double behind_s = newest == nullptr ? 0.0 :
                                                DepthHistory::stampSeconds(newest->header) -
                                                    DepthHistory::stampSeconds(masks_->header);
    if (behind_s > max_mask_age_s_)
    {
        why = std::format(
            "the last masks are {:.1f} s behind the camera; the detector has not seen the object "
            "since",
            behind_s);
        return std::nullopt;
    }

    const std::set<std::string_view> labels = labelsOf(*masks_);
    const std::string_view           track  = trackOf(labels, object_id);
    if (track.empty())
    {
        why = std::format("nothing called '{}' is being tracked; there is", object_id);
        for (const std::string_view label : labels)
        {
            why += std::format(" '{}'", label);
        }
        return std::nullopt;
    }

    const Intrinsics    intrinsics{ camera_info_->k[0],
                                 camera_info_->k[4],
                                 camera_info_->k[2],
                                 camera_info_->k[5] };
    const DepthView     view{ masks_depth_->data,
                          masks_depth_->width,
                          masks_depth_->height,
                          masks_depth_->step };
    std::vector<Point3> points;
    for (const canopy_msgs::msg::InstanceMask& instance : masks_->instances)
    {
        const MaskView mask{ instance.data,
                             instance.roi.x_offset,
                             instance.roi.y_offset,
                             instance.roi.width,
                             instance.roi.height };
        if (instance.label != track)
        {
            continue;
        }
        if (mask.data.size() != static_cast<std::size_t>(mask.width) * mask.height ||
            mask.x + mask.width > view.width || mask.y + mask.height > view.height)
        {
            why = std::format("the mask of '{}' does not fit the depth frame", track);
            return std::nullopt;
        }
        const std::vector<Point3> part = deproject(
            view,
            mask,
            erodeMask(mask, mask_erosion_px_),
            intrinsics,
            min_depth_m_,
            max_depth_m_);
        points.insert(points.end(), part.begin(), part.end());
    }
    gateByMedianDepth(points, depth_gate_m_);

    tf2::Transform to_up;
    try
    {
        tf2::fromMsg(
            tf_buffer_.lookupTransform(up_frame_, masks_->header.frame_id, masks_->header.stamp)
                .transform,
            to_up);
    }
    catch (const tf2::TransformException& error)
    {
        why = std::format("cannot place the object: {}", error.what());
        return std::nullopt;
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp    = masks_->header.stamp;
    cloud.header.frame_id = up_frame_;
    cloud.is_dense        = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> out(cloud, "x");
    for (const Point3& point : points)
    {
        const tf2::Vector3 at = to_up * tf2::Vector3(point.x, point.y, point.z);
        out[0]                = static_cast<float>(at.x());
        out[1]                = static_cast<float>(mirror ? -at.y() : at.y());
        out[2]                = static_cast<float>(at.z());
        ++out;
    }
    return cloud;
}

void G1GraspSource::onRequest(
    const std::shared_ptr<rmw_request_id_t>&        id,
    const std::shared_ptr<GenerateGrasps::Request>& request)
{
    const bool other_hand = !request->hand.empty() && request->hand != hand_;
    if (other_hand && !mirror_other_hand_)
    {
        refuse(
            *id,
            std::format(
                "grasps are generated for the {} hand only: the model is asked about that hand, "
                "and mirror_other_hand is off",
                hand_));
        return;
    }
    std::string why;
    const auto  cloud = objectCloud(request->object_id, other_hand, why);
    if (!cloud)
    {
        refuse(*id, why);
        return;
    }
    if (!model_->service_is_ready())
    {
        refuse(*id, std::format("nothing serves {}; is GraspGenX up?", model_->get_service_name()));
        return;
    }
    auto query          = std::make_shared<ProposeGrasps::Request>();
    query->object_cloud = *cloud;
    query->max_grasps   = static_cast<std::uint32_t>(std::max(max_grasps_, 0));
    const auto sent     = model_->async_send_request(
        query,
        [this, id, other_hand, object = request->object_id](
            // rclcpp takes only callbacks that take the future by value.
            // NOLINTNEXTLINE(performance-unnecessary-value-param)
            rclcpp::Client<ProposeGrasps>::SharedFuture future) {
            std::erase_if(asked_, [&id](const Asked& asked) { return asked.id == id; });
            const auto& found = future.get();
            if (!found->success)
            {
                refuse(*id, std::format("no grasp on '{}': {}", object, found->message));
                return;
            }
            GenerateGrasps::Response answer;
            answer.ok      = true;
            answer.header  = found->header;
            answer.message = std::format(
                "{} grasps on '{}'{}",
                found->grasps.size(),
                object,
                other_hand ? std::format(", mirrored from the {} hand's", hand_) : "");
            for (const auto& grasp : found->grasps)
            {
                answer.grasps.push_back(other_hand ? mirrored(grasp.pose) : grasp.pose);
                answer.scores.push_back(grasp.score);
            }
            service_->send_response(*id, answer);
        });
    asked_.push_back({ .id        = id,
                       .object_id = request->object_id,
                       .sent      = sent.request_id,
                       .until     = std::chrono::steady_clock::now() +
                                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(model_timeout_s_)) });
}

void G1GraspSource::refuseOverdue()
{
    const auto now = std::chrono::steady_clock::now();
    for (const Asked& asked : asked_)
    {
        if (now < asked.until)
        {
            continue;
        }
        model_->remove_pending_request(asked.sent);
        refuse(
            *asked.id,
            std::format(
                "no grasp on '{}': {} did not answer within {:.0f} s; did GraspGenX end?",
                asked.object_id,
                model_->get_service_name(),
                model_timeout_s_));
    }
    std::erase_if(asked_, [now](const Asked& asked) { return now >= asked.until; });
}

void G1GraspSource::refuse(rmw_request_id_t& id, const std::string& why)
{
    GenerateGrasps::Response answer;
    answer.ok      = false;
    answer.message = why;
    service_->send_response(id, answer);
}

}  // namespace g1_perception
